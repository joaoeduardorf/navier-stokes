namespace NavierStokes.Core;

public enum Lateral { Parede, ParedeLisa, EntradaSaida, Periodica }

/// <summary>
/// Navier-Stokes incompressível 2D (densidade 1):
///   ∂u/∂t + (u·∇)u = −∇p + ν∇²u + f,   ∇·u = 0
/// Malha deslocada (MAC): u nas faces verticais, v nas horizontais, p no centro.
/// Convecção em forma conservativa com limitador de Koren, difusão central,
/// Runge-Kutta 2 (SSP) e projeção da pressão em cada estágio.
/// </summary>
public sealed class Fluido2D
{
    private const int G = 2; // camadas de células fantasmas

    public readonly int Nx, Ny, S;
    public readonly double H;
    public readonly Lateral Lados;
    /// <summary>Verdadeiro: piso e teto sem atrito. Falso: o fluido gruda neles.</summary>
    public readonly bool PisoTetoLiso;

    public double Viscosidade = 0.001;
    public double VelocidadeEntrada = 1;
    public double VelocidadeTampa;
    /// <summary>Divergência residual aceita na projeção (unidade: 1/tempo).</summary>
    public double ToleranciaDivergencia = 2e-3;
    public bool ComConveccao = true, ComPressao = true, ComViscosidade = true;
    public Func<double, (double R, double G, double B)>? CorantePorAltura;

    public double[] U, V;
    public readonly double[] Fx, Fy;
    public readonly double[][] Corante = new double[3][];
    public readonly SolverPressao Solver;
    private bool _temForca;

    private double[] _u1, _v1;
    private readonly double[] _du, _dv;
    private double[] _corTmp;
    private readonly bool[] _solido;
    // 0 = face livre; 1 = face na superfície de um sólido; 2 = face dentro do sólido
    private readonly byte[] _tipoU, _tipoV;

    public double Tempo { get; private set; }
    public double UltimoDt { get; private set; }
    public bool TemSolido { get; private set; }

    public Fluido2D(int nx, int ny, double altura, Lateral lados, bool pisoTetoLiso)
    {
        Nx = nx; Ny = ny; H = altura / ny; Lados = lados; PisoTetoLiso = pisoTetoLiso;
        S = nx + 1 + 2 * G;
        int n = S * (ny + 1 + 2 * G);
        U = new double[n]; V = new double[n]; Fx = new double[n]; Fy = new double[n];
        _u1 = new double[n]; _v1 = new double[n]; _du = new double[n]; _dv = new double[n];
        _corTmp = new double[n];
        for (int c = 0; c < 3; c++) Corante[c] = new double[n];
        _solido = new bool[n]; _tipoU = new byte[n]; _tipoV = new byte[n];
        Solver = new SolverPressao(nx, ny, lados == Lateral.Periodica);
        AtualizarGeometria();
    }

    // ───────────── Acesso para o acelerador de GPU ─────────────

    /// <summary>Mudam sempre que a CPU altera o estado ou a geometria, para a GPU saber o que reenviar.</summary>
    internal int VersaoEstado { get; private set; }
    internal int VersaoGeometria { get; private set; }
    internal (byte[] U, byte[] V, bool[] Solido) Mascaras => (_tipoU, _tipoV, _solido);
    internal (int De, int Ate) FaixaU => (U0, U1);
    internal bool TemForca => _temForca;

    internal void ConcluirLote(int passos, double dt)
    {
        if (_temForca) { Array.Clear(Fx); Array.Clear(Fy); _temForca = false; }
        Tempo += passos * dt; UltimoDt = dt;
    }

    public double DivergenciaMaxima()
    {
        return Paralelo.Reduzir(Ny, Nx * 2, (j0, j1) =>
        {
            double m = 0;
            for (int j = j0; j < j1; j++)
                for (int i = 0; i < Nx; i++) m = Math.Max(m, Math.Abs(Divergencia(i, j)));
            return (m, 0);
        }, Math.Max).Item1;
    }

    public int I(int i, int j) => (j + G) * S + i + G;
    public double Largura => Nx * H;
    public double Altura => Ny * H;
    private double Nu => ComViscosidade ? Viscosidade : 0;

    // Faixas de faces que o esquema atualiza; as demais são ditadas pelo contorno.
    private int U0 => Lados == Lateral.Periodica ? 0 : 1;
    private int U1 => Lados == Lateral.EntradaSaida ? Nx : Nx - 1;

    public bool Solido(int i, int j) => i >= 0 && i < Nx && j >= 0 && j < Ny && _solido[I(i, j)];
    public double Pressao(int i, int j) => ComPressao ? Solver.P[Solver.Indice(i, j)] : 0;

    // ───────────────────────── Geometria ─────────────────────────

    public void DefinirSolidos(Func<double, double, bool> dentro)
    {
        for (int j = 0; j < Ny; j++)
            for (int i = 0; i < Nx; i++) _solido[I(i, j)] = dentro((i + 0.5) * H, (j + 0.5) * H);
        AtualizarGeometria();
    }

    /// <summary>
    /// Pinta ou apaga um disco sólido. Recusa (e devolve falso) se isso bloquear o túnel inteiro:
    /// um fluido incompressível não teria para onde ir e o problema ficaria sem solução.
    /// </summary>
    public bool Pincel(double x, double y, double raio, bool solido)
    {
        var antes = (bool[])_solido.Clone();
        int margem = Lados == Lateral.EntradaSaida ? 6 : 0;
        for (int j = 0; j < Ny; j++)
            for (int i = margem; i < Nx - margem; i++)
            {
                double dx = (i + 0.5) * H - x, dy = (j + 0.5) * H - y;
                if (dx * dx + dy * dy <= raio * raio) _solido[I(i, j)] = solido;
            }
        if (Lados == Lateral.EntradaSaida && !TemPassagem())
        {
            Array.Copy(antes, _solido, antes.Length);
            return false;
        }
        AtualizarGeometria();
        return true;
    }

    private bool TemPassagem()
    {
        var visto = new bool[_solido.Length];
        var pilha = new Stack<(int, int)>();
        for (int j = 0; j < Ny; j++)
            if (!_solido[I(0, j)]) { visto[I(0, j)] = true; pilha.Push((0, j)); }
        while (pilha.Count > 0)
        {
            var (i, j) = pilha.Pop();
            if (i == Nx - 1) return true;
            foreach (var (a, b) in new[] { (i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1) })
            {
                if (a < 0 || a >= Nx || b < 0 || b >= Ny || _solido[I(a, b)] || visto[I(a, b)]) continue;
                visto[I(a, b)] = true; pilha.Push((a, b));
            }
        }
        return false;
    }

    private void AtualizarGeometria()
    {
        bool per = Lados == Lateral.Periodica;
        bool Sol(int i, int j) => Solido(per ? (i + Nx) % Nx : i, j);
        VersaoGeometria++; VersaoEstado++;
        TemSolido = false;
        for (int j = 0; j < Ny; j++)
            for (int i = 0; i < Nx; i++) TemSolido |= _solido[I(i, j)];
        for (int j = 0; j < Ny; j++)
            for (int i = 0; i <= Nx; i++)
            {
                int k = I(i, j);
                _tipoU[k] = (byte)((Sol(i - 1, j) ? 1 : 0) + (Sol(i, j) ? 1 : 0));
                if (_tipoU[k] != 0) U[k] = 0;
            }
        for (int j = 0; j <= Ny; j++)
            for (int i = 0; i < Nx; i++)
            {
                int k = I(i, j);
                _tipoV[k] = (byte)((Sol(i, j - 1) ? 1 : 0) + (Sol(i, j) ? 1 : 0));
                if (_tipoV[k] != 0) V[k] = 0;
            }
        foreach (var c in Corante)
            for (int k = 0; k < c.Length; k++) if (_solido[k]) c[k] = 0;

        Solver.DefinirFaces(
            (i, j) => _tipoU[I(i, j)] == 0 && (per || (i >= U0 && i <= U1)),
            (i, j) => _tipoV[I(i, j)] == 0 && j > 0 && j < Ny);
    }

    // ───────────────────────── Condições de contorno ─────────────────────────

    private void Contorno(double[] u, double[] v)
    {
        for (int j = 0; j <= Ny; j++)
        {
            int e = I(0, j), d = I(Nx, j);
            switch (Lados)
            {
                case Lateral.Periodica:
                    u[d] = u[e]; u[d + 1] = u[e + 1]; u[d + 2] = u[e + 2]; u[e - 1] = u[d - 1]; u[e - 2] = u[d - 2];
                    v[d] = v[e]; v[d + 1] = v[e + 1]; v[e - 1] = v[d - 1]; v[e - 2] = v[d - 2];
                    break;
                case Lateral.EntradaSaida:
                    double ue = _solido[e] ? 0 : VelocidadeEntrada;
                    u[e] = u[e - 1] = u[e - 2] = ue; u[d + 1] = u[d + 2] = u[d];
                    v[e - 1] = -v[e]; v[e - 2] = -v[e + 1]; v[d] = v[d + 1] = v[d - 1];
                    break;
                default:
                    double s = Lados == Lateral.ParedeLisa ? 1 : -1;
                    u[e] = u[d] = 0;
                    u[e - 1] = -u[e + 1]; u[e - 2] = -u[e + 2]; u[d + 1] = -u[d - 1]; u[d + 2] = -u[d - 2];
                    v[e - 1] = s * v[e]; v[e - 2] = s * v[e + 1]; v[d] = s * v[d - 1]; v[d + 1] = s * v[d - 2];
                    break;
            }
        }
        double q = PisoTetoLiso ? 1 : -1, t2 = PisoTetoLiso ? 0 : 2 * VelocidadeTampa;
        for (int i = -G; i <= Nx + G; i++)
        {
            int b = I(i, 0), t = I(i, Ny);
            v[b] = v[t] = 0;
            v[b - S] = -v[b + S]; v[b - 2 * S] = -v[b + 2 * S]; v[t + S] = -v[t - S]; v[t + 2 * S] = -v[t - 2 * S];
            u[b - S] = q * u[b]; u[b - 2 * S] = q * u[b + S];
            u[t] = t2 + q * u[t - S]; u[t + S] = t2 + q * u[t - 2 * S];
        }
    }

    // ───────────────────────── Termos da equação ─────────────────────────

    /// <summary>Valor na face reconstruído a montante, com limitador de Koren (3ª ordem em regiões suaves, sem oscilar).</summary>
    private static double Face(double vel, double mm, double m, double p, double pp) =>
        vel >= 0 ? Montante(mm, m, p) : Montante(pp, p, m);

    private static double Montante(double uu, double c, double d)
    {
        double a = c - uu, b = d - c;
        if (a * b <= 0) return c;
        double r = a / b;
        return c + 0.5 * Math.Min(2 * r, Math.Min((1 + 2 * r) / 3, 2)) * b;
    }

    /// <summary>(u·∇)u e ν∇²u, componente x, na face k.</summary>
    private void TermosU(double[] u, double[] v, int k, out double conv, out double visc)
    {
        int s = S;
        double ue = 0.5 * (u[k] + u[k + 1]), uo = 0.5 * (u[k - 1] + u[k]);
        double vn = 0.5 * (v[k - 1 + s] + v[k + s]), vs = 0.5 * (v[k - 1] + v[k]);
        conv = (ue * Face(ue, u[k - 1], u[k], u[k + 1], u[k + 2]) - uo * Face(uo, u[k - 2], u[k - 1], u[k], u[k + 1])
              + vn * Face(vn, u[k - s], u[k], u[k + s], u[k + 2 * s]) - vs * Face(vs, u[k - 2 * s], u[k - s], u[k], u[k + s])) / H;
        double n = _tipoU[k + s] == 2 ? -u[k] : u[k + s], b = _tipoU[k - s] == 2 ? -u[k] : u[k - s];
        visc = Nu / (H * H) * (u[k + 1] + u[k - 1] + n + b - 4 * u[k]);
    }

    /// <summary>(u·∇)u e ν∇²u, componente y, na face k.</summary>
    private void TermosV(double[] u, double[] v, int k, out double conv, out double visc)
    {
        int s = S;
        double vn = 0.5 * (v[k] + v[k + s]), vs = 0.5 * (v[k - s] + v[k]);
        double ue = 0.5 * (u[k + 1 - s] + u[k + 1]), uo = 0.5 * (u[k - s] + u[k]);
        conv = (vn * Face(vn, v[k - s], v[k], v[k + s], v[k + 2 * s]) - vs * Face(vs, v[k - 2 * s], v[k - s], v[k], v[k + s])
              + ue * Face(ue, v[k - 1], v[k], v[k + 1], v[k + 2]) - uo * Face(uo, v[k - 2], v[k - 1], v[k], v[k + 1])) / H;
        double l = _tipoV[k + 1] == 2 ? -v[k] : v[k + 1], o = _tipoV[k - 1] == 2 ? -v[k] : v[k - 1];
        visc = Nu / (H * H) * (v[k + s] + v[k - s] + l + o - 4 * v[k]);
    }

    private void Derivada(double[] u, double[] v)
    {
        double c = ComConveccao ? 1 : 0;
        Paralelo.Linhas(Ny, Nx * 20, (j0, j1) =>
        {
            for (int j = j0; j < j1; j++)
            {
                for (int i = U0; i <= U1; i++)
                {
                    int k = I(i, j);
                    if (_tipoU[k] != 0) { _du[k] = 0; continue; }
                    TermosU(u, v, k, out double a, out double d);
                    _du[k] = d - c * a + Fx[k];
                }
                if (j == 0) continue;
                for (int i = 0; i < Nx; i++)
                {
                    int k = I(i, j);
                    if (_tipoV[k] != 0) { _dv[k] = 0; continue; }
                    TermosV(u, v, k, out double a, out double d);
                    _dv[k] = d - c * a + Fy[k];
                }
            }
        });
    }

    // ───────────────────────── Avanço no tempo ─────────────────────────

    public double PassoEstavel()
    {
        double m = Paralelo.Reduzir(Ny, Nx * 2, (j0, j1) =>
        {
            double r = 0;
            for (int j = j0; j < j1; j++)
                for (int i = 0; i < Nx; i++)
                {
                    int k = I(i, j);
                    r = Math.Max(r, Math.Max(Math.Abs(U[k]), Math.Abs(U[k + 1])) + Math.Max(Math.Abs(V[k]), Math.Abs(V[k + S])));
                }
            return (r, 0);
        }, Math.Max).Item1;
        double dt = 1 / ((m + Math.Abs(VelocidadeTampa) + 1e-9) / (0.5 * H) + 4 * Nu / (0.9 * H * H));
        return Math.Min(dt, 0.02);
    }

    public void Passo(double dtMax = double.PositiveInfinity)
    {
        double dt = Math.Min(PassoEstavel(), dtMax);
        double[] u0 = U, v0 = V;

        // Estágio 1: u1 = P[u0 + dt·L(u0)]
        Contorno(u0, v0);
        Derivada(u0, v0);
        Array.Copy(u0, _u1, u0.Length); Array.Copy(v0, _v1, v0.Length);
        Somar(_u1, _v1, u0, v0, 0, dt);
        Projetar(_u1, _v1, dt);

        // Estágio 2: u = P[(u0 + u1 + dt·L(u1)) / 2]
        Contorno(_u1, _v1);
        Derivada(_u1, _v1);
        Somar(_u1, _v1, u0, v0, 0.5, dt);
        Projetar(_u1, _v1, 0.5 * dt);
        Contorno(_u1, _v1);

        (U, _u1) = (_u1, U); (V, _v1) = (_v1, V);
        TransportarCorante(dt);
        if (_temForca) { Array.Clear(Fx); Array.Clear(Fy); _temForca = false; }
        Tempo += dt; UltimoDt = dt; VersaoEstado++;
    }

    private void Somar(double[] u, double[] v, double[] u0, double[] v0, double w, double dt)
    {
        for (int j = 0; j < Ny; j++)
        {
            for (int i = U0; i <= U1; i++) { int k = I(i, j); u[k] = w * u0[k] + (1 - w) * (u[k] + dt * _du[k]); }
            if (j == 0) continue;
            for (int i = 0; i < Nx; i++) { int k = I(i, j); v[k] = w * v0[k] + (1 - w) * (v[k] + dt * _dv[k]); }
        }
    }

    /// <summary>Acha a pressão que torna ∇·u = 0 e subtrai seu gradiente da velocidade.</summary>
    private void Projetar(double[] u, double[] v, double dt)
    {
        Contorno(u, v);
        if (!ComPressao) return;
        // O solver trabalha com p/ρ em unidades de H: b = −H·div(u)·H/dt
        double e = H / dt;
        Paralelo.Linhas(Ny, Nx * 2, (j0, j1) =>
        {
            for (int j = j0; j < j1; j++)
                for (int i = 0; i < Nx; i++)
                {
                    int k = I(i, j);
                    Solver.B[Solver.Indice(i, j)] = _solido[k] ? 0 : -e * (u[k + 1] - u[k] + v[k + S] - v[k]);
                }
        });
        Solver.Resolver(ToleranciaDivergencia * H * e);
        double[] p = Solver.P;
        Paralelo.Linhas(Ny, Nx * 3, (j0, j1) =>
        {
            for (int j = j0; j < j1; j++)
            {
                for (int i = U0; i <= U1; i++)
                {
                    int k = I(i, j), q = Solver.Indice(i, j);
                    if (_tipoU[k] == 0) u[k] -= (p[q] - p[q - 1]) / e;
                }
                if (j == 0) continue;
                for (int i = 0; i < Nx; i++)
                {
                    int k = I(i, j), q = Solver.Indice(i, j);
                    if (_tipoV[k] == 0) v[k] -= (p[q] - p[q - Solver.Passo]) / e;
                }
            }
        });
    }

    private void TransportarCorante(double dt)
    {
        double a = dt / H;
        for (int canal = 0; canal < 3; canal++)
        {
            double[] c = Corante[canal], n = _corTmp;
            for (int j = 0; j < Ny; j++)
            {
                int e = I(0, j), d = I(Nx, j);
                if (Lados == Lateral.Periodica) { c[e - 1] = c[d - 1]; c[e - 2] = c[d - 2]; c[d] = c[e]; c[d + 1] = c[e + 1]; }
                else
                {
                    double entrada = c[e];
                    if (Lados == Lateral.EntradaSaida && CorantePorAltura is { } f)
                    {
                        var (r, g, b) = f((j + 0.5) * H);
                        entrada = canal == 0 ? r : canal == 1 ? g : b;
                    }
                    c[e - 1] = c[e - 2] = entrada; c[d] = c[d + 1] = c[d - 1];
                }
            }
            for (int i = 0; i < Nx; i++)
            {
                int b = I(i, 0), t = I(i, Ny);
                c[b - S] = c[b - 2 * S] = c[b]; c[t] = c[t + S] = c[t - S];
            }
            Paralelo.Linhas(Ny, Nx * 8, (j0, j1) =>
            {
                for (int j = j0; j < j1; j++)
                    for (int i = 0; i < Nx; i++)
                    {
                        int k = I(i, j);
                        if (_solido[k]) { n[k] = 0; continue; }
                        double uo = U[k], ue = U[k + 1], vs = V[k], vn = V[k + S];
                        double fluxo = ue * Face(ue, c[k - 1], c[k], c[k + 1], c[k + 2]) - uo * Face(uo, c[k - 2], c[k - 1], c[k], c[k + 1])
                                     + vn * Face(vn, c[k - S], c[k], c[k + S], c[k + 2 * S]) - vs * Face(vs, c[k - 2 * S], c[k - S], c[k], c[k + S]);
                        n[k] = Math.Clamp(c[k] - a * (fluxo - c[k] * (ue - uo + vn - vs)), 0, 1);
                    }
            });
            (Corante[canal], _corTmp) = (n, c);
        }
    }

    // ───────────────────────── Interação ─────────────────────────

    /// <summary>Força externa f (gaussiana) aplicada só no próximo passo.</summary>
    public void Empurrar(double x, double y, double fx, double fy, double raio)
    {
        _temForca = true;
        for (int j = 0; j < Ny; j++)
            for (int i = 0; i <= Nx; i++)
            {
                int k = I(i, j);
                Fx[k] += fx * Gauss(i * H - x, (j + 0.5) * H - y, raio);
                Fy[k] += fy * Gauss((i + 0.5) * H - x, j * H - y, raio);
            }
    }

    public void Pingar(double x, double y, double raio, double r, double g, double b)
    {
        VersaoEstado++;
        for (int j = 0; j < Ny; j++)
            for (int i = 0; i < Nx; i++)
            {
                int k = I(i, j);
                if (_solido[k]) continue;
                double w = Gauss((i + 0.5) * H - x, (j + 0.5) * H - y, raio);
                Corante[0][k] += w * (r - Corante[0][k]);
                Corante[1][k] += w * (g - Corante[1][k]);
                Corante[2][k] += w * (b - Corante[2][k]);
            }
    }

    private static double Gauss(double dx, double dy, double r) => Math.Exp(-(dx * dx + dy * dy) / (r * r));

    /// <summary>Define a velocidade inicial a partir das funções u(x, y) e v(x, y) e a torna incompressível.</summary>
    public void DefinirVelocidade(Func<double, double, double> u, Func<double, double, double> v)
    {
        for (int j = 0; j <= Ny; j++)
            for (int i = 0; i <= Nx; i++)
            {
                int k = I(i, j);
                if (j < Ny) U[k] = _tipoU[k] == 0 ? u(i * H, (j + 0.5) * H) : 0;
                if (i < Nx) V[k] = _tipoV[k] == 0 ? v((i + 0.5) * H, j * H) : 0;
            }
        VersaoEstado++;
        Projetar(U, V, 1);
        Contorno(U, V);
        Array.Clear(Solver.P);
    }

    // ───────────────────────── Medidas ─────────────────────────

    public (double U, double V) VelocidadeEm(double x, double y)
    {
        double a = Bilinear(U, x / H, y / H - 0.5), b = Bilinear(V, x / H - 0.5, y / H);
        return (a, b);
    }

    private double Bilinear(double[] c, double x, double y)
    {
        x = Math.Clamp(x, -1, Nx); y = Math.Clamp(y, -1, Ny);
        int i = (int)Math.Floor(x), j = (int)Math.Floor(y);
        double fx = x - i, fy = y - j;
        int k = I(i, j);
        return (1 - fy) * ((1 - fx) * c[k] + fx * c[k + 1]) + fy * ((1 - fx) * c[k + S] + fx * c[k + S + 1]);
    }

    /// <summary>Rotacional ∂v/∂x − ∂u/∂y no centro da célula.</summary>
    public double Vorticidade(int i, int j)
    {
        int k = I(i, j), s = S;
        return 0.25 * (V[k + 1] + V[k + 1 + s] - V[k - 1] - V[k - 1 + s] - U[k + s] - U[k + s + 1] + U[k - s] + U[k - s + 1]) / H;
    }

    public double Rapidez(int i, int j)
    {
        int k = I(i, j);
        double u = 0.5 * (U[k] + U[k + 1]), v = 0.5 * (V[k] + V[k + S]);
        return Math.Sqrt(u * u + v * v);
    }

    public double Divergencia(int i, int j)
    {
        int k = I(i, j);
        return _solido[k] ? 0 : (U[k + 1] - U[k] + V[k + S] - V[k]) / H;
    }

    /// <summary>Energia cinética ½∫|u|² e enstrofia ½∫ω².</summary>
    public (double Energia, double Enstrofia) Integrais()
    {
        var (e, z) = Paralelo.Reduzir(Ny, Nx * 4, (j0, j1) =>
        {
            double a = 0, b = 0;
            for (int j = j0; j < j1; j++)
                for (int i = 0; i < Nx; i++)
                {
                    if (_solido[I(i, j)]) continue;
                    double q = Rapidez(i, j), w = Vorticidade(i, j);
                    a += q * q; b += w * w;
                }
            return (a, b);
        }, (a, b) => a + b);
        return (0.5 * e * H * H, 0.5 * z * H * H);
    }

    /// <summary>
    /// Módulo de cada termo da equação no centro das células:
    /// [0] ∂u/∂t, [1] (u·∇)u, [2] ∇p, [3] ν∇²u. Termos desligados valem zero.
    /// </summary>
    public void CalcularTermos(double[][] saida)
    {
        double c = ComConveccao ? 1 : 0;
        Paralelo.Linhas(Ny, Nx * 40, (j0, j1) =>
        {
            Span<double> x = stackalloc double[4], y = stackalloc double[4];
            for (int j = j0; j < j1; j++)
                for (int i = 0; i < Nx; i++)
                {
                    int k = I(i, j);
                    x.Clear(); y.Clear();
                    if (!_solido[k])
                    {
                        FaceU(i, j, c, x); FaceU(i + 1, j, c, x);
                        FaceV(i, j, c, y); FaceV(i, j + 1, c, y);
                    }
                    for (int t = 0; t < 4; t++) saida[t][k] = 0.5 * Math.Sqrt(x[t] * x[t] + y[t] * y[t]);
                }
        });
    }

    private void FaceU(int i, int j, double c, Span<double> s)
    {
        int k = I(i, j);
        if (Lados == Lateral.Periodica && i == Nx) k = I(i = 0, j);
        if (_tipoU[k] != 0 || i < U0 || i > U1) return;
        TermosU(U, V, k, out double a, out double d);
        int q = Solver.Indice(i, j);
        double g = ComPressao ? (Solver.P[q] - Solver.P[q - 1]) / H : 0;
        s[0] += d - c * a - g; s[1] += c * a; s[2] += g; s[3] += d;
    }

    private void FaceV(int i, int j, double c, Span<double> s)
    {
        int k = I(i, j);
        if (_tipoV[k] != 0 || j == 0 || j == Ny) return;
        TermosV(U, V, k, out double a, out double d);
        int q = Solver.Indice(i, j);
        double g = ComPressao ? (Solver.P[q] - Solver.P[q - Solver.Passo]) / H : 0;
        s[0] += d - c * a - g; s[1] += c * a; s[2] += g; s[3] += d;
    }

    /// <summary>
    /// Força do fluido sobre os sólidos (arrasto, sustentação): pressão nas superfícies
    /// mais o fluxo de quantidade de movimento absorvido pelas faces da parede.
    /// </summary>
    public (double Fx, double Fy) ForcaNosSolidos()
    {
        if (!TemSolido) return (0, 0);
        double c = ComConveccao ? 1 : 0, h2 = H * H;
        return Paralelo.Reduzir(Ny, Nx * 3, (j0, j1) =>
        {
            double fx = 0, fy = 0;
            for (int j = j0; j < j1; j++)
                for (int i = U0; i <= U1; i++)
                {
                    int k = I(i, j);
                    if (_tipoU[k] == 1)
                    {
                        fx += Solido(i, j) ? Pressao(i - 1, j) * H : -Pressao(i, j) * H;
                        TermosU(U, V, k, out double a, out double d);
                        fx += h2 * (d - c * a);
                    }
                    else if (_tipoU[k] == 0)
                        fx += 2 * Nu * U[k] * ((_tipoU[k + S] == 2 ? 1 : 0) + (_tipoU[k - S] == 2 ? 1 : 0));
                }
            for (int j = Math.Max(j0, 1); j < j1; j++)
                for (int i = 0; i < Nx; i++)
                {
                    int k = I(i, j);
                    if (_tipoV[k] == 1)
                    {
                        fy += Solido(i, j) ? Pressao(i, j - 1) * H : -Pressao(i, j) * H;
                        TermosV(U, V, k, out double a, out double d);
                        fy += h2 * (d - c * a);
                    }
                    else if (_tipoV[k] == 0)
                        fy += 2 * Nu * V[k] * ((_tipoV[k + 1] == 2 ? 1 : 0) + (_tipoV[k - 1] == 2 ? 1 : 0));
                }
            return (fx, fy);
        }, (a, b) => a + b);
    }
}
