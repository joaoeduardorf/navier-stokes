using System.Windows;
using NavierStokes.Core;
using NavierStokes.Gpu;

namespace NavierStokes.App;

/// <summary>
/// Uma simulação 2D e tudo o que é só dela: fluido, acelerador, partículas marcadoras e imagem.
/// O <see cref="Laboratorio"/> roda uma ou duas, e só a thread dele chama estes métodos.
/// </summary>
internal sealed class Simulacao : IDisposable
{
    private readonly Cena _cena;
    private readonly Fluido2D _f;
    private readonly Frequencimetro _freq = new();
    private readonly double[][] _termos;
    private readonly double[] _rms = new double[5], _campo, _amostra;
    private AceleradorGpu? _gpu;

    private const int NTracos = 700, Cauda = 9;
    private readonly double[,] _tx = new double[NTracos, Cauda], _ty = new double[NTracos, Cauda];
    private readonly double[] _vida = new double[NTracos];
    private readonly Random _rnd = new(7);

    public Fluido2D Fluido => _f;

    public Simulacao(Cena cena, int malha, double reynolds)
    {
        _cena = cena;
        _f = cena.Criar(malha);
        DefinirReynolds(reynolds);
        _termos = [.. Enumerable.Range(0, 5).Select(_ => new double[_f.U.Length])];
        _campo = new double[_f.Nx * _f.Ny];
        _amostra = new double[(_campo.Length + 6) / 7];
        for (int n = 0; n < NTracos; n++) Renascer(n);
    }

    public void DefinirReynolds(double re) => _f.Viscosidade = _cena.ViscosidadePara(re);

    /// <summary>Ângulo de ataque da asa, em graus. Só tem efeito nas cenas com <see cref="Cena.ComAngulo"/>.</summary>
    public double Angulo { get; private set; } = Cena.AnguloInicial;

    /// <summary>Gira a asa com o fluido em movimento. Devolve falso se foi preciso apagar os obstáculos desenhados.</summary>
    public bool Girar(double angulo)
    {
        Angulo = angulo;
        RecomecarMedia();
        return _f.MudarSolidos(Cena.Asa(angulo));
    }

    // ───────────── Média das forças ─────────────

    // Em cordas percorridas pelo fluido: espera o escoamento se ajustar e depois tira a média de alguns ciclos de vórtices.
    private const double CordasAjuste = 2, CordasMedia = 6;
    private double _inicioMedia, _tempoMedia, _somaCl, _somaCd, _tempoAnterior;

    /// <summary>Identifica as condições (Reynolds, termos, obstáculos) da curva por ângulo; se mudar, os pontos antigos não valem mais.</summary>
    public int Curva { get; private set; }
    public void NovaCurva(int id) { Curva = id; RecomecarMedia(); }

    public void RecomecarMedia() { _inicioMedia = _tempoAnterior = _f.Tempo; _tempoMedia = _somaCl = _somaCd = 0; }

    /// <summary>Coeficientes médios no ângulo atual, ou null enquanto a média não tem tempo suficiente.</summary>
    public (double Sustentacao, double Arrasto)? Media =>
        _cena.ComAngulo && _tempoMedia >= CordasMedia * _cena.Comprimento ? (_somaCl / _tempoMedia, _somaCd / _tempoMedia) : null;

    private void Medir(double fx, double fy)
    {
        double dt = _f.Tempo - _tempoAnterior, q = 0.5 * _cena.Comprimento;
        _tempoAnterior = _f.Tempo;
        if (_f.Tempo - _inicioMedia < CordasAjuste * _cena.Comprimento) return;
        _tempoMedia += dt; _somaCl += fy / q * dt; _somaCd += fx / q * dt;
    }

    public void LigarGpu() => _gpu ??= new AceleradorGpu(_f);
    public void DesligarGpu() { var g = _gpu; _gpu = null; g?.Dispose(); }

    /// <summary>Maior passo que o fluido aceita agora, com a folga que um lote na GPU exige.</summary>
    public double PassoAceito => (_gpu is null ? 1 : AceleradorGpu.Folga) * _f.PassoEstavel();

    /// <summary>Leva o fluido exatamente até o instante <paramref name="alvo"/>, em quantos passos forem necessários.</summary>
    public void AvancarAte(double alvo)
    {
        while (alvo - _f.Tempo > 1e-9)
        {
            if (_gpu is not null) _gpu.Avancar(int.MaxValue, alvo - _f.Tempo);
            else _f.Passo(alvo - _f.Tempo);
            if (!double.IsFinite(_f.UltimoDt) || _f.UltimoDt <= 0) return;
        }
        if (!_cena.Aerodinamica) return;
        var (fx, fy) = _f.ForcaNosSolidos();
        _freq.Amostra(_f.Tempo, fy);
        Medir(fx, fy);
    }

    public bool Divergiu => !double.IsFinite(_f.UltimoDt) || !double.IsFinite(_f.U[_f.I(_f.Nx / 2, _f.Ny / 2)]);

    // ───────────── Partículas marcadoras ─────────────

    private void Renascer(int n)
    {
        double x = 0, y = 0;
        for (int t = 0; t < 10; t++)
        {
            x = _rnd.NextDouble() * _f.Largura; y = _rnd.NextDouble() * _f.Altura;
            if (_f.DistanciaAoSolido(x, y) > 0) break;
        }
        for (int c = 0; c < Cauda; c++) { _tx[n, c] = x; _ty[n, c] = y; }
        _vida[n] = 0.5 + 2.5 * _rnd.NextDouble();
    }

    public void MoverTracos(double dt)
    {
        if (dt <= 0) return;
        for (int n = 0; n < NTracos; n++)
        {
            double x = _tx[n, 0], y = _ty[n, 0];
            var (u, v) = _f.VelocidadeEm(x, y);
            (u, v) = _f.VelocidadeEm(x + 0.5 * dt * u, y + 0.5 * dt * v);
            x += dt * u; y += dt * v;
            _vida[n] -= dt;
            if (_vida[n] < 0 || !(x > 0 && x < _f.Largura && y > 0 && y < _f.Altura) || _f.DistanciaAoSolido(x, y) < 0) { Renascer(n); continue; }
            for (int c = Cauda - 1; c > 0; c--) { _tx[n, c] = _tx[n, c - 1]; _ty[n, c] = _ty[n, c - 1]; }
            _tx[n, 0] = x; _ty[n, 0] = y;
        }
    }

    // Três imagens em rodízio: a interface copia a dela muito antes de a simulação voltar a usá-la.
    private readonly int[][] _camadas = [[], [], []];
    private int _camada;

    /// <summary>
    /// Rasteriza os traços numa imagem transparente (BGRA pré-multiplicado). Como linhas vetoriais do WPF,
    /// eles sozinhos cortavam a taxa de quadros pela metade.
    /// </summary>
    private Camada DesenharTracos(bool escuro)
    {
        double esc = Math.Min(1280 / _f.Largura, 720 / _f.Altura);
        int w = (int)(_f.Largura * esc), h = (int)(_f.Altura * esc);
        _camada = (_camada + 1) % 3;
        if (_camadas[_camada].Length != w * h) _camadas[_camada] = new int[w * h];
        int[] px = _camadas[_camada];
        Array.Clear(px);
        int opaco = escuro ? 150 : 175;

        void Ponto(int x, int y, double peso)
        {
            if ((uint)x >= (uint)w || (uint)y >= (uint)h) return;
            int a = (int)(peso * opaco), k = y * w + x;
            if (a <= (px[k] >>> 24)) return;
            px[k] = escuro ? a << 24 | (20 * a / 255) << 16 | (30 * a / 255) << 8 | 45 * a / 255 : a << 24 | a << 16 | a << 8 | a;
        }
        for (int n = 0; n < NTracos; n++)
            for (int c = 0; c + 2 < Cauda; c += 2)
            {
                double x0 = _tx[n, c] * esc - 0.5, y0 = h - _ty[n, c] * esc - 0.5;
                double dx = _tx[n, c + 2] * esc - 0.5 - x0, dy = h - _ty[n, c + 2] * esc - 0.5 - y0;
                int passos = (int)(2 * Math.Max(Math.Abs(dx), Math.Abs(dy)));
                for (int t = 0; t <= passos && passos > 0; t++)
                {
                    double x = x0 + dx * t / passos, y = y0 + dy * t / passos;
                    int i = (int)Math.Floor(x), j = (int)Math.Floor(y);
                    double fx = x - i, fy = y - j;
                    Ponto(i, j, (1 - fx) * (1 - fy)); Ponto(i + 1, j, fx * (1 - fy)); Ponto(i, j + 1, (1 - fx) * fy); Ponto(i + 1, j + 1, fx * fy);
                }
            }
        return new Camada(w, h, px);
    }

    private Camada? _solidos;
    private (Fluido2D?, int) _solidosDe;

    /// <summary>Obstáculos com contorno liso, na resolução da tela. Só é refeito quando a geometria muda.</summary>
    private Camada? DesenharSolidos()
    {
        if (_solidosDe == (_f, _f.VersaoGeometria)) return _solidos;
        _solidosDe = (_f, _f.VersaoGeometria);
        if (!_f.TemSolido) return _solidos = null;
        double esc = Math.Min(1280 / _f.Largura, 720 / _f.Altura);
        int w = (int)(_f.Largura * esc), h = (int)(_f.Altura * esc);
        var px = new int[w * h];
        var f = _f;
        Parallel.For(0, h, j =>
        {
            for (int i = 0; i < w; i++)
            {
                // A distância, medida em pixels, dá a cobertura do pixel de borda.
                double d = f.DistanciaAoSolido((i + 0.5) / esc, f.Altura - (j + 0.5) / esc) * esc;
                int a = (int)(255 * Math.Clamp(0.5 - d, 0, 1));
                px[j * w + i] = a << 24 | (0x4A * a / 255) << 16 | (0x55 * a / 255) << 8 | 0x60 * a / 255;
            }
        });
        return _solidos = new Camada(w, h, px);
    }

    /// <summary>
    /// Leva a cor do fluido para a primeira camada de células sólidas, que a camada dos obstáculos cobre.
    /// Sem isso, a ampliação da imagem misturaria preto na borda.
    /// </summary>
    private void EstenderSobSolidos(int[] px)
    {
        int nx = _f.Nx, ny = _f.Ny;
        for (int j = 0; j < ny; j++)
            for (int i = 0; i < nx; i++)
            {
                if (!_f.Solido(i, j)) continue;
                int r = 0, g = 0, b = 0, n = 0;
                for (int dj = -1; dj <= 1; dj++)
                    for (int di = -1; di <= 1; di++)
                    {
                        int a = i + di, c = j + dj;
                        if (a < 0 || a >= nx || c < 0 || c >= ny || _f.Solido(a, c)) continue;
                        int cor = px[(ny - 1 - c) * nx + a];
                        r += cor >> 16 & 255; g += cor >> 8 & 255; b += cor & 255; n++;
                    }
                if (n > 0) px[(ny - 1 - j) * nx + i] = Paleta.Empacotar(r / n, g / n, b / n);
            }
    }

    // ───────────── Imagem ─────────────

    /// <summary>Calcula os termos e o campo da vista. Devolve a amplitude dele, para as simulações usarem a mesma escala de cor.</summary>
    public double Medir(Vista vista)
    {
        var f = _f;
        int nx = f.Nx, ny = f.Ny;
        f.CalcularTermos(_termos);
        for (int t = 0; t < 5; t++)
        {
            double s = 0;
            foreach (double x in _termos[t]) s += x * x;
            _rms[t] = Math.Sqrt(s / (nx * ny));
        }
        if (vista == Vista.Corante) return 0;
        double mediaP = 0;
        if (vista == Vista.Pressao)
        {
            int n = 0;
            for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) if (!f.Solido(i, j)) { mediaP += f.Pressao(i, j); n++; }
            mediaP /= Math.Max(n, 1);
        }
        Parallel.For(0, ny, j =>
        {
            for (int i = 0; i < nx; i++)
                _campo[j * nx + i] = f.Solido(i, j) ? 0 : vista switch
                {
                    Vista.Rapidez => f.Rapidez(i, j),
                    Vista.Vorticidade => f.Vorticidade(i, j),
                    Vista.Pressao => f.Pressao(i, j) - mediaP,
                    Vista.Temperatura => f.Temperatura[f.I(i, j)],
                    _ => _termos[vista - Vista.TermoTempo][f.I(i, j)],
                };
        });
        if (vista == Vista.Temperatura) return 1; // escala fixa: de 0 no teto a 1 no piso
        // Percentil 98, para um pico isolado não apagar o resto.
        for (int i = 0, k = 0; k < _campo.Length; k += 7) _amostra[i++] = Math.Abs(_campo[k]);
        Array.Sort(_amostra);
        return Math.Max(_amostra[(int)(_amostra.Length * 0.98)], 1e-6);
    }

    /// <summary>Retrato do instante, com o campo que <see cref="Medir"/> deixou pronto.</summary>
    public Quadro Fotografar(Vista vista, double escala, bool comTracos, Point? mouse, double ritmo, int serie)
    {
        var f = _f;
        int nx = f.Nx, ny = f.Ny;
        var px = new int[nx * ny];
        double min = 0, max = 0;
        if (vista == Vista.Corante)
        {
            double[] r = f.Corante[0], g = f.Corante[1], b = f.Corante[2];
            Parallel.For(0, ny, j =>
            {
                for (int i = 0; i < nx; i++)
                {
                    int k = f.I(i, j);
                    px[(ny - 1 - j) * nx + i] = f.Solido(i, j) ? 0 : Paleta.Empacotar((int)(r[k] * 255), (int)(g[k] * 255), (int)(b[k] * 255));
                }
            });
        }
        else
        {
            bool sinal = vista is Vista.Vorticidade or Vista.Pressao;
            var pal = sinal || vista == Vista.Temperatura ? Paleta.Divergente : Paleta.Sequencial;
            max = escala; min = sinal ? -escala : 0;
            double piso = min, faixa = max - min;
            Parallel.For(0, ny, j =>
            {
                for (int i = 0; i < nx; i++)
                    px[(ny - 1 - j) * nx + i] = f.Solido(i, j) ? 0 : pal.Cor((_campo[j * nx + i] - piso) / faixa);
            });
        }
        if (f.TemSolido) EstenderSobSolidos(px);

        Sonda? sonda = null;
        if (mouse is { } m)
        {
            int i = (int)(m.X / f.H), j = (int)(m.Y / f.H);
            if (i >= 0 && i < nx && j >= 0 && j < ny)
                sonda = new(m.X, m.Y, f.Rapidez(i, j), f.Vorticidade(i, j), f.Pressao(i, j), f.DistanciaAoSolido(m.X, m.Y) < 0);
        }
        var (en, z) = f.Integrais();
        var (fx, fy) = f.ForcaNosSolidos();
        double q = 0.5 * _cena.Comprimento;
        return new Quadro(nx, ny, f.Largura, f.Altura, px, comTracos ? DesenharTracos(vista is Vista.Vorticidade or Vista.Pressao or Vista.Temperatura) : null, DesenharSolidos(), f.Tempo, ritmo, en, z, fx / q, fy / q,
            _freq.Frequencia * _cena.Comprimento, [.. _rms], min, max, sonda, serie, Curva, Angulo, f.ComCalor ? f.Nusselt() : 1);
    }

    public void Dispose() => DesligarGpu();
}
