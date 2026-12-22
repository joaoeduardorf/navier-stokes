using System.Collections.Concurrent;
using System.Diagnostics;
using System.Windows;
using NavierStokes.Core;

namespace NavierStokes.App;

public enum Vista { Corante, Rapidez, Vorticidade, Pressao, TermoTempo, TermoConveccao, TermoPressao, TermoViscoso, TermoEmpuxo, Temperatura }

/// <summary>Ponto dos gráficos. Registrado pela simulação, para não depender da taxa de quadros da tela.</summary>
public readonly record struct Amostra(int Serie, int Qual, double Tempo, double Energia, double Enstrofia, double Arrasto, double Sustentacao, double Conveccao, double Nusselt);

/// <summary>Coeficientes médios da asa num ângulo. Curva é a mesma do quadro enquanto as condições não mudam.</summary>
public readonly record struct PontoPolar(int Qual, int Curva, double Angulo, double Sustentacao, double Arrasto);

/// <summary>Termos da equação que podem ser desligados.</summary>
public enum Termo { Conveccao, Pressao, Viscosidade }

public sealed record Sonda(double X, double Y, double Rapidez, double Vorticidade, double Pressao, bool Solido);

public sealed record Camada(int Largura, int Altura, int[] Pixels);

/// <summary>Retrato imutável de um instante, pronto para a tela.</summary>
public sealed record Quadro(
    int Nx, int Ny, double Largura, double Altura, int[] Pixels, Camada? Tracos, Camada? Solidos,
    double Tempo, double Ritmo, double Energia, double Enstrofia, double Arrasto, double Sustentacao, double? Frequencia,
    double[] Termos, double Minimo, double Maximo, Sonda? Sonda, int Serie, int Curva, double Angulo, double Nusselt);

/// <summary>
/// Roda a simulação 2D, ou duas para comparar, numa thread própria. A interface manda comandos por uma fila e
/// lê sempre o quadro mais recente, então nenhuma das duas espera pela outra.
/// Na comparação, as duas (0 = A, 1 = B) avançam até exatamente o mesmo instante e recebem os mesmos gestos do mouse.
/// </summary>
public sealed class Laboratorio : IDisposable
{
    private readonly ConcurrentQueue<Action> _comandos = new();
    private readonly Thread _thread;
    private volatile bool _sair;
    private Quadro[]? _ultimo;
    public readonly ConcurrentQueue<Amostra> Amostras = new();
    public readonly ConcurrentQueue<PontoPolar> Polar = new();

    // Só a thread da simulação toca nestes campos.
    private Simulacao[] _sims = [];
    private Cena _cena = Cena.Todas[0];
    private readonly double[] _reynolds = new double[2];
    private readonly bool[,] _ligado = { { true, true, true }, { true, true, true } };
    private readonly double[] _angulo = [Cena.AnguloInicial, Cena.AnguloInicial];
    private int _curva;
    private bool _comparar, _usarGpu;

    /// <summary>Ângulos medidos pela varredura, em graus.</summary>
    public static readonly double[] AngulosVarredura = [.. Enumerable.Range(0, 13).Select(k => 2.5 * k)];
    private volatile int _varrendo = -1;
    /// <summary>Posição da varredura em <see cref="AngulosVarredura"/>, ou −1 se não há varredura.</summary>
    public int Varrendo => _varrendo;
    private double _escala, _divida, _proximaAmostra;
    private Vista _vistaAnterior;
    private int _serie, _malha = 96, _passosPorLote = 8;
    private double _fx, _fy, _arrX, _arrY;
    private bool _empurrando;
    private Point? _mouse;

    // Escritos pela interface, lidos pela simulação.
    public volatile bool Rodando = true, MostrarTracos = true;
    public volatile Vista Vista = Vista.Corante;

    public event Action<string>? Aviso;
    public event Action? GpuDesligada;

    public Laboratorio()
    {
        _reynolds[0] = _cena.ReInicial; _reynolds[1] = _cena.ReComparar;
        Montar();
        _thread = new Thread(Laco) { IsBackground = true, Name = "Simulação 2D" };
        _thread.Start();
    }

    /// <summary>Quadro mais recente ainda não lido: um por simulação.</summary>
    public Quadro[]? PegarQuadros() => Interlocked.Exchange(ref _ultimo, null);

    public void TrocarCena(Cena cena, double reA, double reB, int malha) => _comandos.Enqueue(() =>
    {
        _cena = cena; _reynolds[0] = reA; _reynolds[1] = reB; _malha = malha;
        Montar();
    });

    /// <summary>Ao ligar, as duas recomeçam do mesmo estado inicial. Ao desligar, a A segue de onde estava.</summary>
    public void Comparar(bool sim) => _comandos.Enqueue(() =>
    {
        if (_comparar == sim) return;
        _comparar = sim;
        if (sim) { Montar(); return; }
        _sims[1].Dispose();
        _sims = [_sims[0]];
    });

    public void DefinirReynolds(int qual, double re) => _comandos.Enqueue(() =>
    {
        _reynolds[qual] = re;
        if (qual >= _sims.Length) return;
        _sims[qual].DefinirReynolds(re);
        MudaramCondicoes(qual);
    });

    /// <summary>Os pontos já medidos da curva deixam de valer; uma varredura em andamento recomeça.</summary>
    private void MudaramCondicoes(int qual)
    {
        _sims[qual].NovaCurva(++_curva);
        if (_varrendo > 0) _varrendo = 0;
    }

    public void DefinirAngulo(int qual, double graus) => _comandos.Enqueue(() => _angulo[qual] = graus);

    /// <summary>Mede a asa em todos os <see cref="AngulosVarredura"/>, o mais depressa que a máquina conseguir.</summary>
    public void Varrer(bool sim) => _comandos.Enqueue(() =>
    {
        _varrendo = sim && _cena.ComAngulo ? 0 : -1;
        if (_varrendo == 0) for (int k = 0; k < _sims.Length; k++) MudaramCondicoes(k);
    });

    private void AplicarAngulos()
    {
        if (!_cena.ComAngulo) return;
        bool coube = true;
        for (int k = 0; k < _sims.Length; k++)
        {
            double a = _varrendo >= 0 ? AngulosVarredura[_varrendo] : _angulo[k];
            if (_sims[k].Angulo != a) coube &= _sims[k].Girar(a);
        }
        if (!coube) Aviso?.Invoke("A asa nesse ângulo fecharia o túnel, então os obstáculos desenhados foram apagados.");
    }

    /// <summary>Publica as médias prontas e, na varredura, passa ao próximo ângulo quando todas estiverem prontas.</summary>
    private void PublicarMedias()
    {
        bool todas = true;
        for (int k = 0; k < _sims.Length; k++)
            if (_sims[k].Media is { } m) Polar.Enqueue(new(k, _sims[k].Curva, _sims[k].Angulo, m.Sustentacao, m.Arrasto));
            else todas = false;
        if (todas && _varrendo >= 0) _varrendo = _varrendo + 1 < AngulosVarredura.Length ? _varrendo + 1 : -1;
    }

    public void Ligar(int qual, Termo termo, bool sim) => _comandos.Enqueue(() =>
    {
        _ligado[qual, (int)termo] = sim;
        if (qual >= _sims.Length) return;
        AplicarTermos(qual);
        MudaramCondicoes(qual);
    });

    private void AplicarTermos(int qual)
    {
        var f = _sims[qual].Fluido;
        f.ComConveccao = _ligado[qual, (int)Termo.Conveccao];
        f.ComPressao = _ligado[qual, (int)Termo.Pressao];
        f.ComViscosidade = _ligado[qual, (int)Termo.Viscosidade];
    }

    public void UsarGpu(bool usar) => _comandos.Enqueue(() => { _usarGpu = usar; PrepararGpu(); });

    /// <summary>Cria ou descarta os aceleradores da cena atual. Se a placa falhar, segue na CPU de onde estava.</summary>
    private void PrepararGpu()
    {
        _passosPorLote = 8;
        foreach (var s in _sims) s.DesligarGpu();
        if (!_usarGpu) return;
        try { foreach (var s in _sims) s.LigarGpu(); }
        catch (Exception e) { DesistirDaGpu(e); }
    }

    private void DesistirDaGpu(Exception e)
    {
        foreach (var s in _sims) try { s.DesligarGpu(); } catch (Exception) { }
        _usarGpu = false;
        Aviso?.Invoke($"A placa de vídeo falhou ({e.Message.Trim()}). O cálculo continua no processador.");
        GpuDesligada?.Invoke();
    }

    public void Mouse(Point? p) => _comandos.Enqueue(() => _mouse = p);

    /// <summary>Empurrão contínuo: a velocidade do mouse vira a força externa f.</summary>
    public void Empurrar(double x, double y, double vx, double vy) => _comandos.Enqueue(() =>
    {
        _empurrando = true; _arrX = x; _arrY = y;
        double m = Math.Sqrt(vx * vx + vy * vy), lim = m > 3 ? 3 / m : 1;
        _fx = vx * lim * 12; _fy = vy * lim * 12;
    });
    public void Soltar() => _comandos.Enqueue(() => _empurrando = false);

    public void Pincel(double x, double y, double raio, bool solido) => _comandos.Enqueue(() =>
    {
        // As duas têm sempre a mesma geometria, então aceitam ou recusam juntas.
        bool coube = true;
        foreach (var s in _sims) coube &= s.Fluido.Pincel(x, y, raio, solido);
        if (coube) for (int k = 0; k < _sims.Length; k++) MudaramCondicoes(k);
        else Aviso?.Invoke("O fluido precisa de uma passagem: fechar o túnel deixaria a equação sem solução.");
    });

    private void Montar()
    {
        foreach (var s in _sims) s.Dispose();
        _sims = [.. Enumerable.Range(0, _comparar ? 2 : 1).Select(k => new Simulacao(_cena, _malha, _reynolds[k]))];
        _varrendo = -1;
        for (int k = 0; k < _sims.Length; k++) { AplicarTermos(k); _sims[k].NovaCurva(++_curva); }
        AplicarAngulos();
        _escala = 0; _divida = 0; _proximaAmostra = 0; _serie++; _empurrando = false;
        PrepararGpu();
    }

    private void Laco()
    {
        var relogio = Stopwatch.StartNew();
        double anterior = 0, ritmo = 0;
        while (!_sair)
        {
            double inicio = relogio.Elapsed.TotalSeconds;
            double real = Math.Min(inicio - anterior, 0.05);
            anterior = inicio;
            while (_comandos.TryDequeue(out var c)) c();
            AplicarAngulos();

            double avancado = 0;
            if (Rodando)
            {
                // Meta: 0,6 unidade de tempo do fluido por segundo; se a máquina não acompanha, roda mais devagar.
                // A varredura não tem meta: usa tudo o que a máquina der.
                bool varrendo = _varrendo >= 0;
                _divida = varrendo ? 1 : Math.Min(_divida + real * 0.6, 0.05);
                double antes = _sims[0].Fluido.Tempo;
                // Na GPU, um lote de passos por quadro; no processador, passo a passo enquanto houver tempo.
                if (_usarGpu) { if (_divida > 0) AvancarNaGpu(relogio); }
                else while (_divida > 0 && relogio.Elapsed.TotalSeconds - inicio < (varrendo ? 0.04 : 0.014)) Avancar(1);
                avancado = _sims[0].Fluido.Tempo - antes;
                if (_sims.Any(s => s.Divergiu))
                {
                    Montar(); avancado = 0;
                    Aviso?.Invoke("A solução numérica divergiu e a cena foi reiniciada.");
                }
            }
            if (real > 0) ritmo += (avancado / real - ritmo) * 0.05;
            var quadros = Fotografar(avancado, ritmo);
            if (avancado > 0 && quadros[0].Tempo >= _proximaAmostra)
            {
                _proximaAmostra = quadros[0].Tempo + 0.03;
                for (int k = 0; k < quadros.Length; k++)
                {
                    var q = quadros[k];
                    Amostras.Enqueue(new(q.Serie, k, q.Tempo, q.Energia, q.Enstrofia, q.Arrasto, q.Sustentacao, q.Termos[1], q.Nusselt));
                }
            }
            if (avancado > 0) PublicarMedias();
            Interlocked.Exchange(ref _ultimo, quadros);

            double sobra = 0.016 - (relogio.Elapsed.TotalSeconds - inicio);
            if (sobra > 0.001) Thread.Sleep((int)(sobra * 1000));
        }
    }

    /// <summary>
    /// Avança todas as simulações até um mesmo instante. A mais exigente define o tamanho do trecho; dentro dele,
    /// cada uma usa os passos que quiser.
    /// </summary>
    private void Avancar(int passos)
    {
        if (_empurrando)
            foreach (var s in _sims)
            {
                s.Fluido.Empurrar(_arrX, _arrY, _fx, _fy, 0.05);
                s.RecomecarMedia(); // o empurrão estragaria a média das forças
                s.Fluido.Pingar(_arrX, _arrY, 0.035, 0.98, 0.98, 0.95);
            }
        // Parte da mais adiantada: se a GPU falhar entre uma e outra, a que ficou para trás alcança.
        double t = _sims.Max(s => s.Fluido.Tempo);
        double trecho = passos * _sims.Min(s => s.PassoAceito);
        if (_usarGpu) trecho = Math.Min(trecho, _divida);
        _divida -= trecho;
        Cada(s => s.AvancarAte(t + trecho));
    }

    private void AvancarNaGpu(Stopwatch relogio)
    {
        double t0 = relogio.Elapsed.TotalMilliseconds;
        bool completo = _passosPorLote * _sims.Min(s => s.PassoAceito) <= _divida;
        try { Avancar(_passosPorLote); }
        catch (Exception e) { DesistirDaGpu((e as AggregateException)?.InnerException ?? e); return; }
        // Cada lote tem um custo fixo de leitura. O mínimo de 8 passos evita que, com a máquina ocupada,
        // esse custo passe a dominar e o fluido quase pare.
        double ms = relogio.Elapsed.TotalMilliseconds - t0;
        if (ms > 40) _passosPorLote = Math.Max(_passosPorLote - Math.Max(1, _passosPorLote / 8), 8);
        else if (ms < 28 && completo) _passosPorLote = Math.Min(_passosPorLote + 1, 40);
    }

    private void Cada(Action<Simulacao> acao)
    {
        if (_sims.Length == 1) acao(_sims[0]); else Parallel.ForEach(_sims, acao);
    }

    private Quadro[] Fotografar(double avancado, double ritmo)
    {
        var (vista, tracos) = (Vista, MostrarTracos);
        var amplitudes = new double[_sims.Length];
        Parallel.For(0, _sims.Length, k =>
        {
            if (tracos) _sims[k].MoverTracos(avancado);
            amplitudes[k] = _sims[k].Medir(vista);
        });
        // Uma escala só, senão a mesma cor significaria valores diferentes em A e B. Suavizada no tempo.
        double alvo = amplitudes.Max();
        _escala = _escala == 0 || vista != _vistaAnterior ? alvo : _escala + 0.06 * (alvo - _escala);
        _vistaAnterior = vista;
        var quadros = new Quadro[_sims.Length];
        Parallel.For(0, _sims.Length, k => quadros[k] = _sims[k].Fotografar(vista, _escala, tracos, _mouse, ritmo, _serie));
        return quadros;
    }

    public void Dispose()
    {
        _sair = true;
        if (_thread.Join(1000)) foreach (var s in _sims) s.Dispose();
    }
}
