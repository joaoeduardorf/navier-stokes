using System.Collections.Concurrent;
using System.Diagnostics;
using System.Windows;
using System.Windows.Media;
using NavierStokes.Core;

namespace NavierStokes.App;

public enum Vista { Corante, Rapidez, Vorticidade, Pressao, TermoTempo, TermoConveccao, TermoPressao, TermoViscoso }

/// <summary>Ponto dos gráficos. Registrado pela simulação, para não depender da taxa de quadros da tela.</summary>
public readonly record struct Amostra(int Serie, double Tempo, double Energia, double Enstrofia, double Arrasto, double Sustentacao, double Conveccao);

public sealed record Sonda(double X, double Y, double Rapidez, double Vorticidade, double Pressao, bool Solido);

/// <summary>Retrato imutável de um instante, pronto para a tela.</summary>
public sealed record Quadro(
    int Nx, int Ny, double Largura, double Altura, int[] Pixels, Geometry Tracos,
    double Tempo, double Ritmo, double Energia, double Enstrofia, double Arrasto, double Sustentacao, double? Frequencia,
    double[] Termos, double Minimo, double Maximo, Sonda? Sonda, int Serie);

/// <summary>
/// Roda a simulação 2D numa thread própria. A interface manda comandos por uma fila e
/// lê sempre o quadro mais recente, então nenhuma das duas espera pela outra.
/// </summary>
public sealed class Laboratorio : IDisposable
{
    private readonly ConcurrentQueue<Action> _comandos = new();
    private readonly Thread _thread;
    private volatile bool _sair;
    private Quadro? _ultimo;
    public readonly ConcurrentQueue<Amostra> Amostras = new();

    // Só a thread da simulação toca nestes campos.
    private Cena _cena = Cena.Todas[0];
    private Fluido2D _f;
    private Frequencimetro _freq = new();
    private double[][] _termos = [];
    private double[] _campo = [], _amostra = [];
    private double _escala, _divida, _proximaAmostra;
    private int _serie, _malha = 96;
    private double _fx, _fy, _arrX, _arrY;
    private bool _empurrando;
    private Point? _mouse;

    private const int NTracos = 700, Cauda = 9;
    private readonly double[,] _tx = new double[NTracos, Cauda], _ty = new double[NTracos, Cauda];
    private readonly double[] _vida = new double[NTracos];
    private readonly Random _rnd = new(7);

    // Escritos pela interface, lidos pela simulação.
    public volatile bool Rodando = true, MostrarTracos = true;
    public volatile Vista Vista = Vista.Corante;
    private double _reynolds;

    public event Action<string>? Aviso;

    public Laboratorio()
    {
        _reynolds = _cena.ReInicial;
        _f = null!;
        Montar();
        _thread = new Thread(Laco) { IsBackground = true, Name = "Simulação 2D" };
        _thread.Start();
    }

    public Quadro? PegarQuadro() => Interlocked.Exchange(ref _ultimo, null);
    public void Comandar(Action<Fluido2D> acao) => _comandos.Enqueue(() => acao(_f));
    public void TrocarCena(Cena cena, double re, int malha) => _comandos.Enqueue(() => { _cena = cena; _reynolds = re; _malha = malha; Montar(); });
    public void DefinirReynolds(double re) => _comandos.Enqueue(() => { _reynolds = re; _f.Viscosidade = _cena.ViscosidadePara(re); });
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
        if (!_f.Pincel(x, y, raio, solido)) Aviso?.Invoke("O fluido precisa de uma passagem: fechar o túnel deixaria a equação sem solução.");
    });

    private void Montar()
    {
        bool c = _f?.ComConveccao ?? true, p = _f?.ComPressao ?? true, v = _f?.ComViscosidade ?? true;
        _f = _cena.Criar(_malha);
        (_f.ComConveccao, _f.ComPressao, _f.ComViscosidade) = (c, p, v);
        _f.Viscosidade = _cena.ViscosidadePara(_reynolds);
        _termos = [.. Enumerable.Range(0, 4).Select(_ => new double[_f.U.Length])];
        _campo = new double[_f.Nx * _f.Ny];
        _amostra = new double[(_campo.Length + 6) / 7];
        _freq = new(); _escala = 0; _divida = 0; _proximaAmostra = 0; _serie++; _empurrando = false;
        for (int n = 0; n < NTracos; n++) Renascer(n);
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

            double avancado = 0;
            if (Rodando)
            {
                // Meta: 0,6 unidade de tempo do fluido por segundo; se a máquina não acompanha, roda mais devagar.
                _divida = Math.Min(_divida + real * 0.6, 0.03);
                while (_divida > 0 && relogio.Elapsed.TotalSeconds - inicio < 0.014)
                {
                    if (_empurrando)
                    {
                        _f.Empurrar(_arrX, _arrY, _fx, _fy, 0.05);
                        _f.Pingar(_arrX, _arrY, 0.035, 0.98, 0.98, 0.95);
                    }
                    _f.Passo();
                    double dt = _f.UltimoDt;
                    _divida -= dt; avancado += dt;
                    if (_cena.Aerodinamica) _freq.Amostra(_f.Tempo, _f.ForcaNosSolidos().Fy);
                }
                if (!double.IsFinite(_f.UltimoDt) || !double.IsFinite(_f.U[_f.I(_f.Nx / 2, _f.Ny / 2)]))
                {
                    Montar();
                    Aviso?.Invoke("A solução numérica divergiu e a cena foi reiniciada.");
                }
            }
            if (real > 0) ritmo += (avancado / real - ritmo) * 0.05;
            MoverTracos(avancado);
            var q = Fotografar(ritmo);
            if (avancado > 0 && q.Tempo >= _proximaAmostra)
            {
                _proximaAmostra = q.Tempo + 0.03;
                Amostras.Enqueue(new(q.Serie, q.Tempo, q.Energia, q.Enstrofia, q.Arrasto, q.Sustentacao, q.Termos[1]));
            }
            Interlocked.Exchange(ref _ultimo, q);

            double sobra = 0.016 - (relogio.Elapsed.TotalSeconds - inicio);
            if (sobra > 0.001) Thread.Sleep((int)(sobra * 1000));
        }
    }

    // ───────────── Partículas marcadoras ─────────────

    private void Renascer(int n)
    {
        double x = 0, y = 0;
        for (int t = 0; t < 10; t++)
        {
            x = _rnd.NextDouble() * _f.Largura; y = _rnd.NextDouble() * _f.Altura;
            if (!_f.Solido((int)(x / _f.H), (int)(y / _f.H))) break;
        }
        for (int c = 0; c < Cauda; c++) { _tx[n, c] = x; _ty[n, c] = y; }
        _vida[n] = 0.5 + 2.5 * _rnd.NextDouble();
    }

    private void MoverTracos(double dt)
    {
        if (dt <= 0 || !MostrarTracos) return;
        for (int n = 0; n < NTracos; n++)
        {
            double x = _tx[n, 0], y = _ty[n, 0];
            var (u, v) = _f.VelocidadeEm(x, y);
            (u, v) = _f.VelocidadeEm(x + 0.5 * dt * u, y + 0.5 * dt * v);
            x += dt * u; y += dt * v;
            _vida[n] -= dt;
            if (_vida[n] < 0 || !(x > 0 && x < _f.Largura && y > 0 && y < _f.Altura) || _f.Solido((int)(x / _f.H), (int)(y / _f.H))) { Renascer(n); continue; }
            for (int c = Cauda - 1; c > 0; c--) { _tx[n, c] = _tx[n, c - 1]; _ty[n, c] = _ty[n, c - 1]; }
            _tx[n, 0] = x; _ty[n, 0] = y;
        }
    }

    /// <summary>Geometria em unidades do domínio, com y para baixo.</summary>
    private Geometry DesenharTracos()
    {
        if (!MostrarTracos) return Geometry.Empty;
        var g = new StreamGeometry();
        using (var ctx = g.Open())
            for (int n = 0; n < NTracos; n++)
            {
                if (Math.Abs(_tx[n, 0] - _tx[n, Cauda - 1]) + Math.Abs(_ty[n, 0] - _ty[n, Cauda - 1]) < 0.002) continue;
                ctx.BeginFigure(new Point(_tx[n, 0], _f.Altura - _ty[n, 0]), false, false);
                for (int c = 2; c < Cauda; c += 2) ctx.LineTo(new Point(_tx[n, c], _f.Altura - _ty[n, c]), true, true);
            }
        g.Freeze();
        return g;
    }

    // ───────────── Imagem ─────────────

    private Quadro Fotografar(double ritmo)
    {
        var f = _f;
        int nx = f.Nx, ny = f.Ny;
        var vista = Vista;
        var px = new int[nx * ny];
        f.CalcularTermos(_termos);
        double[] rms = new double[4];
        for (int t = 0; t < 4; t++)
        {
            double s = 0;
            foreach (double x in _termos[t]) s += x * x;
            rms[t] = Math.Sqrt(s / (nx * ny));
        }
        double min = 0, max = 0;
        int cinza = Paleta.Empacotar(0x4A, 0x55, 0x60);

        if (vista == Vista.Corante)
        {
            double[] r = f.Corante[0], g = f.Corante[1], b = f.Corante[2];
            for (int j = 0; j < ny; j++)
                for (int i = 0; i < nx; i++)
                {
                    int k = f.I(i, j);
                    px[(ny - 1 - j) * nx + i] = f.Solido(i, j) ? cinza : Paleta.Empacotar((int)(r[k] * 255), (int)(g[k] * 255), (int)(b[k] * 255));
                }
        }
        else
        {
            double mediaP = 0;
            if (vista == Vista.Pressao)
            {
                int n = 0;
                for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) if (!f.Solido(i, j)) { mediaP += f.Pressao(i, j); n++; }
                mediaP /= Math.Max(n, 1);
            }
            for (int j = 0; j < ny; j++)
                for (int i = 0; i < nx; i++)
                    _campo[j * nx + i] = f.Solido(i, j) ? 0 : vista switch
                    {
                        Vista.Rapidez => f.Rapidez(i, j),
                        Vista.Vorticidade => f.Vorticidade(i, j),
                        Vista.Pressao => f.Pressao(i, j) - mediaP,
                        _ => _termos[vista - Vista.TermoTempo][f.I(i, j)],
                    };
            // Escala pelo percentil 98, suavizada no tempo, para um pico isolado não apagar o resto.
            for (int i = 0, k = 0; k < _campo.Length; k += 7) _amostra[i++] = Math.Abs(_campo[k]);
            Array.Sort(_amostra);
            double alvo = Math.Max(_amostra[(int)(_amostra.Length * 0.98)], 1e-6);
            _escala = _escala == 0 || vista != _vistaAnterior ? alvo : _escala + 0.06 * (alvo - _escala);
            bool sinal = vista is Vista.Vorticidade or Vista.Pressao;
            var pal = sinal ? Paleta.Divergente : Paleta.Sequencial;
            max = _escala; min = sinal ? -_escala : 0;
            for (int j = 0; j < ny; j++)
                for (int i = 0; i < nx; i++)
                    px[(ny - 1 - j) * nx + i] = f.Solido(i, j) ? cinza : pal.Cor((_campo[j * nx + i] - min) / (max - min));
        }
        _vistaAnterior = vista;

        Sonda? sonda = null;
        if (_mouse is { } m)
        {
            int i = (int)(m.X / f.H), j = (int)(m.Y / f.H);
            if (i >= 0 && i < nx && j >= 0 && j < ny)
                sonda = new(m.X, m.Y, f.Rapidez(i, j), f.Vorticidade(i, j), f.Pressao(i, j), f.Solido(i, j));
        }
        var (en, z) = f.Integrais();
        var (fx, fy) = f.ForcaNosSolidos();
        double q = 0.5 * _cena.Comprimento;
        return new Quadro(nx, ny, f.Largura, f.Altura, px, DesenharTracos(), f.Tempo, ritmo, en, z, fx / q, fy / q,
            _freq.Frequencia * _cena.Comprimento, rms, min, max, sonda, _serie);
    }
    private Vista _vistaAnterior;

    public void Dispose() { _sair = true; _thread.Join(500); }
}
