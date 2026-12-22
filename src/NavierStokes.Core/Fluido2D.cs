namespace NavierStokes.Core;

public enum Lateral { Parede, ParedeLisa, EntradaSaida, Periodica }

/// <summary>
/// Navier-Stokes incompressível 2D (densidade 1):
///   ∂u/∂t + (u·∇)u = −∇p + ν∇²u + f,   ∇·u = 0
/// Malha deslocada (MAC): u nas faces verticais, v nas horizontais, p no centro.
/// Convecção em forma conservativa com limitador de Koren, difusão central,
/// Runge-Kutta 2 (SSP) e projeção da pressão em cada estágio.
///
/// Os sólidos são dados pela distância até a superfície, não por células cheias ou vazias. Nas células cortadas,
/// a vazão usa a fração aberta de cada face e o atrito usa a distância real até a parede.
///
/// Com <see cref="ComCalor"/>, a temperatura vai de 1 no piso a 0 no teto e o fluido quente recebe empuxo (aproximação
/// de Boussinesq). A velocidade de referência é a de queda livre, √(gβΔT·altura) = 1.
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
    /// <summary>Piso aquecido e teto frio. Sem isso, a temperatura não existe para o fluido.</summary>
    public bool ComCalor;
    /// <summary>Viscosidade dividida pela difusividade do calor; 0,71 é o ar.</summary>
    public double Prandtl = 0.71;
    public Func<double, (double R, double G, double B)>? CorantePorAltura;
    /// <summary>Forma do perfil de entrada em função de y; multiplica VelocidadeEntrada. Sem ele, a entrada é uniforme.</summary>
    public Func<double, double>? PerfilEntrada;

    public double[] U, V;
    public readonly double[] Fx, Fy;
    public readonly double[][] Corante = new double[3][];
    public double[] Temperatura;
    public readonly SolverPressao Solver;
    private bool _temForca;

    private double[] _u1, _v1;
    private readonly double[] _du, _dv;
    private double[] _corTmp;
    // Distância com sinal até o sólido (positiva no fluido), em pontos espaçados de H/2: cantos, faces e centros.
    private readonly double[] _dist;
    private readonly bool[] _solido;            // células sem nenhuma face aberta
    private readonly double[] _abU, _abV;       // fração aberta de cada face, 0 a 1
    private readonly double[] _atritoU, _atritoV; // soma de H/distância das paredes vizinhas à face
    private readonly bool[] _juntoU, _juntoV;   // faces no sólido ou cuja equação é alterada por ele
    private readonly byte[] _paredeU, _paredeV; // vizinhos do outro lado da parede: 1 leste, 2 oeste, 4 norte, 8 sul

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
        _corTmp = new double[n]; Temperatura = new double[n];
        for (int c = 0; c < 3; c++) Corante[c] = new double[n];
        _dist = new double[(2 * nx + 1) * (2 * ny + 1)];
        Array.Fill(_dist, 1e3);
        _solido = new bool[n]; _abU = new double[n]; _abV = new double[n];
        _atritoU = new double[n]; _atritoV = new double[n]; _paredeU = new byte[n]; _paredeV = new byte[n];
        _juntoU = new bool[n]; _juntoV = new bool[n];
        Solver = new SolverPressao(nx, ny, lados == Lateral.Periodica);
        AtualizarGeometria();
    }

    // ───────────── Acesso para o acelerador de GPU ─────────────

    /// <summary>Mudam sempre que a CPU altera o estado ou a geometria, para a GPU saber o que reenviar.</summary>
    internal int VersaoEstado { get; private set; }
    public int VersaoGeometria { get; private set; }
    internal (double[] Abertura, double[] Atrito, byte[] Parede) GeometriaU => (_abU, _atritoU, _paredeU);
    internal (double[] Abertura, double[] Atrito, byte[] Parede) GeometriaV => (_abV, _atritoV, _paredeV);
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
    internal double Difusividade => ComCalor ? Viscosidade / Prandtl : 0;

    // Faixas de faces que o esquema atualiza; as demais são ditadas pelo contorno.
    private int U0 => Lados == Lateral.Periodica ? 0 : 1;
    private int U1 => Lados == Lateral.EntradaSaida ? Nx : Nx - 1;

    /// <summary>Célula totalmente dentro de um sólido.</summary>
    public bool Solido(int i, int j) => i >= 0 && i < Nx && j >= 0 && j < Ny && _solido[I(i, j)];

    /// <summary>Distância com sinal até o sólido mais próximo; negativa dentro dele.</summary>
    public double DistanciaAoSolido(double x, double y)
    {
        double a = Math.Clamp(2 * x / H, 0, 2 * Nx - 1e-9), b = Math.Clamp(2 * y / H, 0, 2 * Ny - 1e-9);
        int i = (int)a, j = (int)b, k = j * (2 * Nx + 1) + i;
        double fx = a - i, fy = b - j;
        return (1 - fy) * ((1 - fx) * _dist[k] + fx * _dist[k + 1]) + fy * ((1 - fx) * _dist[k + 2 * Nx + 1] + fx * _dist[k + 2 * Nx + 2]);
    }

    internal double Entrada(int j) => _abU[I(0, j)] > 0 ? VelocidadeEntrada * (PerfilEntrada?.Invoke((j + 0.5) * H) ?? 1) : 0;

    public double Pressao(int i, int j) => ComPressao ? Solver.P[Solver.Indice(i, j)] : 0;

    // ───────────────────────── Geometria ─────────────────────────

    /// <param name="distancia">Distância com sinal até a superfície: positiva no fluido, negativa no sólido.</param>
    public void DefinirSolidos(Func<double, double, double> distancia)
    {
        _pinceladas.Clear();
        Preencher(distancia);
        AtualizarGeometria();
    }

    private void Preencher(Func<double, double, double> distancia) => Parallel.For(0, 2 * Ny + 1, b =>
    {
        for (int a = 0; a <= 2 * Nx; a++) _dist[b * (2 * Nx + 1) + a] = distancia(0.5 * a * H, 0.5 * b * H);
    });

    // O que já foi desenhado com o pincel, para refazer quando o sólido da cena muda de forma.
    private readonly List<(double X, double Y, double Raio, bool Solido)> _pinceladas = [];

    /// <summary>
    /// Troca o sólido da cena com o fluido em movimento e mantém os obstáculos desenhados.
    /// Se juntos eles bloquearem o túnel, descarta os desenhados e devolve falso.
    /// </summary>
    public bool MudarSolidos(Func<double, double, double> distancia)
    {
        Preencher(distancia);
        foreach (var (x, y, raio, solido) in _pinceladas) Carimbar(x, y, raio, solido);
        AtualizarGeometria();
        if (_pinceladas.Count == 0 || Lados != Lateral.EntradaSaida || TemPassagem()) return true;
        DefinirSolidos(distancia);
        return false;
    }

    /// <summary>
    /// Pinta ou apaga um disco sólido. Recusa (e devolve falso) se isso bloquear o túnel inteiro:
    /// um fluido incompressível não teria para onde ir e o problema ficaria sem solução.
    /// </summary>
    public bool Pincel(double x, double y, double raio, bool solido)
    {
        var antes = (double[])_dist.Clone();
        Carimbar(x, y, raio, solido);
        AtualizarGeometria();
        if (Lados == Lateral.EntradaSaida && !TemPassagem())
        {
            Array.Copy(antes, _dist, antes.Length);
            AtualizarGeometria();
            return false;
        }
        _pinceladas.Add((x, y, raio, solido));
        return true;
    }

    private void Carimbar(double x, double y, double raio, bool solido)
    {
        int margem = Lados == Lateral.EntradaSaida ? 12 : 0;
        for (int b = 0; b <= 2 * Ny; b++)
            for (int a = margem; a <= 2 * Nx - margem; a++)
            {
                double dx = 0.5 * a * H - x, dy = 0.5 * b * H - y, d = Math.Sqrt(dx * dx + dy * dy) - raio;
                int k = b * (2 * Nx + 1) + a;
                // União com o disco para pintar; diferença para apagar.
                _dist[k] = solido ? Math.Min(_dist[k], d) : Math.Max(_dist[k], -d);
            }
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
            int k = I(i, j);
            foreach (var (a, b, ab) in new[] { (i + 1, j, _abU[k + 1]), (i - 1, j, _abU[k]), (i, j + 1, _abV[k + S]), (i, j - 1, _abV[k]) })
            {
                if (ab == 0 || a < 0 || a >= Nx || b < 0 || b >= Ny || visto[I(a, b)]) continue;
                visto[I(a, b)] = true; pilha.Push((a, b));
            }
        }
        return false;
    }

    private void AtualizarGeometria()
    {
        bool per = Lados == Lateral.Periodica;
        VersaoGeometria++; VersaoEstado++;
        TemSolido = false;
        int la = 2 * Nx + 1;
        double Dist(int a, int b) => _dist[Math.Clamp(b, 0, 2 * Ny) * la + (per ? (a + 2 * Nx) % (2 * Nx) : Math.Clamp(a, 0, 2 * Nx))];

        // Fração do segmento p–q que fica no fluido, supondo a distância linear entre os dois pontos.
        static double Fracao(double p, double q) => p >= 0 && q >= 0 ? 1 : p < 0 && q < 0 ? 0 : Math.Max(p, q) / (Math.Abs(p) + Math.Abs(q));
        static double Abertura(double p, double m, double q)
        {
            double f = 0.5 * (Fracao(p, m) + Fracao(m, q));
            return f < 0.02 ? 0 : f; // frestas ínfimas só atrapalhariam o solver de pressão
        }
        void Paredes(int a, int b, int k, double[] abertura, double[] atrito, byte[] parede)
        {
            atrito[k] = 0; parede[k] = 0;
            if (abertura[k] == 0) return;
            double d = Dist(a, b);
            // Face aberta cujo centro já está no sólido: velocidade praticamente nula.
            if (d <= 0) { atrito[k] = 80; parede[k] = 15; return; }
            for (int v = 0; v < 4; v++)
            {
                double viz = v switch { 0 => Dist(a + 2, b), 1 => Dist(a - 2, b), 2 => Dist(a, b + 2), _ => Dist(a, b - 2) };
                if (viz >= 0) continue;
                parede[k] |= (byte)(1 << v);
                atrito[k] += 1 / Math.Max(d / (d - viz), 0.01);
            }
        }
        for (int j = 0; j <= Ny; j++)
            for (int i = 0; i <= Nx; i++)
            {
                int k = I(i, j), a = 2 * i, b = 2 * j;
                if (j < Ny)
                {
                    _abU[k] = Abertura(Dist(a, b), Dist(a, b + 1), Dist(a, b + 2));
                    Paredes(a, b + 1, k, _abU, _atritoU, _paredeU);
                    if (_abU[k] == 0) U[k] = 0;
                }
                if (i < Nx)
                {
                    _abV[k] = Abertura(Dist(a, b), Dist(a + 1, b), Dist(a + 2, b));
                    Paredes(a + 1, b, k, _abV, _atritoV, _paredeV);
                    if (_abV[k] == 0) V[k] = 0;
                }
            }
        // Fantasmas laterais, lidas pelos fluxos junto às bordas.
        for (int j = 0; j <= Ny; j++)
        {
            int e = I(0, j), d = I(Nx, j);
            _abU[e - 1] = per ? _abU[d - 1] : _abU[e]; _abU[d + 1] = per ? _abU[e + 1] : _abU[d];
            _abV[e - 1] = per ? _abV[d - 1] : _abV[e]; _abV[d] = _abV[d + 1] = per ? _abV[e] : _abV[d - 1];
        }
        for (int j = 0; j < Ny; j++)
            for (int i = 0; i < Nx; i++)
            {
                int k = I(i, j);
                bool era = _solido[k];
                _solido[k] = _abU[k] + _abU[k + 1] + _abV[k] + _abV[k + S] == 0;
                TemSolido |= _abU[k] < 1 || _abV[k] < 1;
                if (era && !_solido[k]) Temperatura[k] = ComCalor ? TemperaturaParada((j + 0.5) * H) : 0;
                if (era && !_solido[k] && CorantePorAltura is { } cor) // célula descoberta: recebe a cor da entrada
                    (Corante[0][k], Corante[1][k], Corante[2][k]) = cor((j + 0.5) * H);
            }
        for (int j = 0; j < Ny; j++)
            for (int i = 0; i <= Nx; i++)
            {
                int k = I(i, j);
                _juntoU[k] = _paredeU[k] != 0 || _abU[k] * _abU[k + 1] * _abU[k - 1] * _abV[k] * _abV[k - 1] * _abV[k + S] * _abV[k + S - 1] < 1;
                _juntoV[k] = i < Nx && j > 0 && (_paredeV[k] != 0 || _abV[k] * _abV[k + S] * _abV[k - S] * _abU[k] * _abU[k + 1] * _abU[k - S] * _abU[k + 1 - S] < 1);
            }
        foreach (var c in Corante)
            for (int k = 0; k < c.Length; k++) if (_solido[k]) c[k] = 0;
        for (int k = 0; k < Temperatura.Length; k++) if (_solido[k]) Temperatura[k] = 0;

        Solver.DefinirFaces(
            (i, j) => per || (i >= U0 && i <= U1) ? _abU[I(i, j)] : 0,
            (i, j) => j > 0 && j < Ny ? _abV[I(i, j)] : 0);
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
                    double ue = j < Ny ? Entrada(j) : 0;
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

    /// <summary>
    /// (u·∇)u e ν∇²u, componente x, na face k. A convecção usa a vazão real (velocidade × fração aberta).
    /// Dividir pela maior abertura, e não pelo volume, mantém o passo de tempo estável em células minúsculas.
    /// A difusão não inclui o atrito com as paredes, que é <see cref="_atritoU"/>·ν·u/H².
    /// </summary>
    private void TermosU(double[] u, double[] v, int k, out double conv, out double visc)
    {
        int s = S;
        double c = _abU[k], cl = 0.5 * (c + _abU[k + 1]), co = 0.5 * (c + _abU[k - 1]);
        double cn = 0.5 * (_abV[k - 1 + s] + _abV[k + s]), cs = 0.5 * (_abV[k - 1] + _abV[k]);
        double ue = 0.5 * (c * u[k] + _abU[k + 1] * u[k + 1]), uo = 0.5 * (_abU[k - 1] * u[k - 1] + c * u[k]);
        double vn = 0.5 * (_abV[k - 1 + s] * v[k - 1 + s] + _abV[k + s] * v[k + s]), vs = 0.5 * (_abV[k - 1] * v[k - 1] + _abV[k] * v[k]);
        double vol = Math.Max(Math.Max(c, Math.Max(cl, co)), Math.Max(cn, cs));
        conv = (ue * Face(ue, u[k - 1], u[k], u[k + 1], u[k + 2]) - uo * Face(uo, u[k - 2], u[k - 1], u[k], u[k + 1])
              + vn * Face(vn, u[k - s], u[k], u[k + s], u[k + 2 * s]) - vs * Face(vs, u[k - 2 * s], u[k - s], u[k], u[k + s])
              - u[k] * (ue - uo + vn - vs)) / (H * vol);
        visc = Nu / (H * H) * Vizinhos(u, k, _paredeU[k]);
    }

    /// <summary>(u·∇)u e ν∇²u, componente y, na face k.</summary>
    private void TermosV(double[] u, double[] v, int k, out double conv, out double visc)
    {
        int s = S;
        double c = _abV[k], cn = 0.5 * (c + _abV[k + s]), cs = 0.5 * (c + _abV[k - s]);
        double cl = 0.5 * (_abU[k + 1 - s] + _abU[k + 1]), co = 0.5 * (_abU[k - s] + _abU[k]);
        double vn = 0.5 * (c * v[k] + _abV[k + s] * v[k + s]), vs = 0.5 * (_abV[k - s] * v[k - s] + c * v[k]);
        double ue = 0.5 * (_abU[k + 1 - s] * u[k + 1 - s] + _abU[k + 1] * u[k + 1]), uo = 0.5 * (_abU[k - s] * u[k - s] + _abU[k] * u[k]);
        double vol = Math.Max(Math.Max(c, Math.Max(cl, co)), Math.Max(cn, cs));
        conv = (vn * Face(vn, v[k - s], v[k], v[k + s], v[k + 2 * s]) - vs * Face(vs, v[k - 2 * s], v[k - s], v[k], v[k + s])
              + ue * Face(ue, v[k - 1], v[k], v[k + 1], v[k + 2]) - uo * Face(uo, v[k - 2], v[k - 1], v[k], v[k + 1])
              - v[k] * (ue - uo + vn - vs)) / (H * vol);
        visc = Nu / (H * H) * Vizinhos(v, k, _paredeV[k]);
    }

    /// <summary>Soma das diferenças para os vizinhos que não estão atrás de uma parede.</summary>
    private double Vizinhos(double[] c, int k, byte parede)
    {
        double m = c[k];
        if (parede == 0) return c[k + 1] + c[k - 1] + c[k + S] + c[k - S] - 4 * m;
        return ((parede & 1) != 0 ? 0 : c[k + 1] - m) + ((parede & 2) != 0 ? 0 : c[k - 1] - m)
             + ((parede & 4) != 0 ? 0 : c[k + S] - m) + ((parede & 8) != 0 ? 0 : c[k - S] - m);
    }

    /// <summary>
    /// Empuxo na face horizontal k, na altura j·H. É medido em relação ao fluido parado, cuja temperatura cai em linha reta
    /// do piso ao teto: essa parte só somaria uma pressão hidrostática, que esconderia a pressão do movimento.
    /// </summary>
    private double Empuxo(int k, int j) => ComCalor ? 0.5 * (Temperatura[k] + Temperatura[k - S]) - TemperaturaParada(j * H) : 0;

    private double TemperaturaParada(double y) => 1 - y / Altura;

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
                    if (_abU[k] == 0) { _du[k] = 0; continue; }
                    TermosU(u, v, k, out double a, out double d);
                    _du[k] = d - c * a + Fx[k];
                }
                if (j == 0) continue;
                for (int i = 0; i < Nx; i++)
                {
                    int k = I(i, j);
                    if (_abV[k] == 0) { _dv[k] = 0; continue; }
                    TermosV(u, v, k, out double a, out double d);
                    _dv[k] = d - c * a + Fy[k] + Empuxo(k, j);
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
        double dt = 1 / ((m + Math.Abs(VelocidadeTampa) + 1e-9) / (0.5 * H) + 4 * Math.Max(Nu, Difusividade) / (0.9 * H * H));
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
        if (ComCalor) TransportarCalor(dt);
        if (_temForca) { Array.Clear(Fx); Array.Clear(Fy); _temForca = false; }
        Tempo += dt; UltimoDt = dt; VersaoEstado++;
    }

    private void Somar(double[] u, double[] v, double[] u0, double[] v0, double w, double dt)
    {
        double[] p = Solver.P;
        double a = (1 - w) * dt, atrito = a * Nu / (H * H), grad = ComPressao ? a / H : 0;
        for (int j = 0; j < Ny; j++)
        {
            for (int i = U0; i <= U1; i++)
            {
                int k = I(i, j);
                double r = w * u0[k] + (1 - w) * (u[k] + dt * _du[k]);
                if (_atritoU[k] > 0) { int q = Solver.Indice(i, j); r = ComAtrito(r, atrito * _atritoU[k], grad * (p[q] - p[q - 1])); }
                u[k] = r;
            }
            if (j == 0) continue;
            for (int i = 0; i < Nx; i++)
            {
                int k = I(i, j);
                double r = w * v0[k] + (1 - w) * (v[k] + dt * _dv[k]);
                if (_atritoV[k] > 0) { int q = Solver.Indice(i, j); r = ComAtrito(r, atrito * _atritoV[k], grad * (p[q] - p[q - Solver.Passo])); }
                v[k] = r;
            }
        }
    }

    /// <summary>
    /// Atrito da parede de forma implícita, porque ela pode estar arbitrariamente perto. O gradiente de pressão anterior
    /// entra na conta e sai em seguida (a projeção o aplica), para que o regime permanente não dependa do passo de tempo.
    /// </summary>
    private static double ComAtrito(double u, double atrito, double gradiente) => (u - gradiente) / (1 + atrito) + gradiente;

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
                    Solver.B[Solver.Indice(i, j)] = -e * (_abU[k + 1] * u[k + 1] - _abU[k] * u[k] + _abV[k + S] * v[k + S] - _abV[k] * v[k]);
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
                    if (_abU[k] > 0) u[k] -= (p[q] - p[q - 1]) / e;
                }
                if (j == 0) continue;
                for (int i = 0; i < Nx; i++)
                {
                    int k = I(i, j), q = Solver.Indice(i, j);
                    if (_abV[k] > 0) v[k] -= (p[q] - p[q - Solver.Passo]) / e;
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
            Transportar(c, n, a, 0);
            (Corante[canal], _corTmp) = (n, c);
        }
    }

    /// <summary>Um passo de transporte e difusão de c para n. As células fantasmas de c já devem estar preenchidas.</summary>
    /// <param name="a">dt/H.</param>
    /// <param name="dif">Difusividade dividida por H.</param>
    private void Transportar(double[] c, double[] n, double a, double dif) => Paralelo.Linhas(Ny, Nx * 8, (j0, j1) =>
    {
        for (int j = j0; j < j1; j++)
            for (int i = 0; i < Nx; i++)
            {
                int k = I(i, j);
                if (_solido[k]) { n[k] = 0; continue; }
                double ao = _abU[k], ae = _abU[k + 1], asul = _abV[k], an = _abV[k + S];
                double uo = ao * U[k], ue = ae * U[k + 1], vs = asul * V[k], vn = an * V[k + S];
                double vol = Math.Max(Math.Max(ao, ae), Math.Max(asul, an)), m = c[k];
                double fluxo = ue * Face(ue, c[k - 1], m, c[k + 1], c[k + 2]) - uo * Face(uo, c[k - 2], c[k - 1], m, c[k + 1])
                             + vn * Face(vn, c[k - S], m, c[k + S], c[k + 2 * S]) - vs * Face(vs, c[k - 2 * S], c[k - S], m, c[k + S]);
                double calor = dif == 0 ? 0 : dif * (ae * (c[k + 1] - m) + ao * (c[k - 1] - m) + an * (c[k + S] - m) + asul * (c[k - S] - m));
                n[k] = Math.Clamp(m - a / vol * (fluxo - m * (ue - uo + vn - vs) - calor), 0, 1);
            }
    });

    /// <summary>Piso a 1, teto a 0; paredes laterais e obstáculos não deixam o calor passar.</summary>
    private void TransportarCalor(double dt)
    {
        double[] c = Temperatura;
        for (int j = 0; j < Ny; j++)
        {
            int e = I(0, j), d = I(Nx, j);
            if (Lados == Lateral.Periodica) { c[e - 1] = c[d - 1]; c[e - 2] = c[d - 2]; c[d] = c[e]; c[d + 1] = c[e + 1]; }
            else { c[e - 1] = c[e - 2] = c[e]; c[d] = c[d + 1] = c[d - 1]; }
        }
        for (int i = 0; i < Nx; i++)
        {
            int b = I(i, 0), t = I(i, Ny);
            c[b - S] = 2 - c[b]; c[b - 2 * S] = 2 - c[b + S]; c[t] = -c[t - S]; c[t + S] = -c[t - 2 * S];
        }
        Transportar(c, _corTmp, dt / H, Difusividade / H);
        (Temperatura, _corTmp) = (_corTmp, c);
    }

    public void DefinirTemperatura(Func<double, double, double> t)
    {
        for (int j = 0; j < Ny; j++)
            for (int i = 0; i < Nx; i++)
            {
                int k = I(i, j);
                Temperatura[k] = _solido[k] ? 0 : Math.Clamp(t((i + 0.5) * H, (j + 0.5) * H), 0, 1);
            }
        VersaoEstado++;
    }

    /// <summary>Número de Nusselt: calor que atravessa o fluido, dividido pelo que passaria se ele ficasse parado. Média do piso e do teto.</summary>
    public double Nusselt()
    {
        double s = 0;
        for (int i = 0; i < Nx; i++)
        {
            int b = I(i, 0), t = I(i, Ny);
            s += _abV[b] * (1 - Temperatura[b]) + _abV[t] * Temperatura[t - S];
        }
        return s / Nx * Ny; // (ΔT na meia célula)/(H/2), média das duas placas, sobre ΔT/altura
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
                if (j < Ny) U[k] = _abU[k] > 0 ? u(i * H, (j + 0.5) * H) : 0;
                if (i < Nx) V[k] = _abV[k] > 0 ? v((i + 0.5) * H, j * H) : 0;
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
        return (_abU[k + 1] * U[k + 1] - _abU[k] * U[k] + _abV[k + S] * V[k + S] - _abV[k] * V[k]) / H;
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
    /// [0] ∂u/∂t, [1] (u·∇)u, [2] ∇p, [3] ν∇²u, [4] empuxo. Termos desligados valem zero.
    /// </summary>
    public void CalcularTermos(double[][] saida)
    {
        double c = ComConveccao ? 1 : 0;
        Paralelo.Linhas(Ny, Nx * 40, (j0, j1) =>
        {
            Span<double> x = stackalloc double[5], y = stackalloc double[5];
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
                    for (int t = 0; t < 5; t++) saida[t][k] = 0.5 * Math.Sqrt(x[t] * x[t] + y[t] * y[t]);
                }
        });
    }

    private void FaceU(int i, int j, double c, Span<double> s)
    {
        int k = I(i, j);
        if (Lados == Lateral.Periodica && i == Nx) k = I(i = 0, j);
        if (_abU[k] == 0 || i < U0 || i > U1) return;
        TermosU(U, V, k, out double a, out double d);
        d -= Nu / (H * H) * _atritoU[k] * U[k];
        int q = Solver.Indice(i, j);
        double g = ComPressao ? (Solver.P[q] - Solver.P[q - 1]) / H : 0;
        s[0] += d - c * a - g; s[1] += c * a; s[2] += g; s[3] += d;
    }

    private void FaceV(int i, int j, double c, Span<double> s)
    {
        int k = I(i, j);
        if (_abV[k] == 0 || j == 0 || j == Ny) return;
        TermosV(U, V, k, out double a, out double d);
        d -= Nu / (H * H) * _atritoV[k] * V[k];
        int q = Solver.Indice(i, j);
        double g = ComPressao ? (Solver.P[q] - Solver.P[q - Solver.Passo]) / H : 0;
        double f = Empuxo(k, j);
        s[0] += d - c * a - g + f; s[1] += c * a; s[2] += g; s[3] += d; s[4] += f;
    }

    /// <summary>
    /// Força do fluido sobre os sólidos (arrasto, sustentação), pelo balanço de quantidade de movimento: tudo o que entra
    /// na faixa de faces junto aos sólidos e vem do fluido livre. Usa os mesmos fluxos do esquema, então equivale a medir
    /// numa caixa distante, e evita estimar a pressão exatamente na parede. Despreza a inércia do fluido dentro da faixa.
    /// </summary>
    public (double Fx, double Fy) ForcaNosSolidos()
    {
        if (!TemSolido) return (0, 0);
        double nu = Nu / H, c = ComConveccao ? 1 : 0;
        return Paralelo.Reduzir(Ny, Nx * 2, (j0, j1) =>
        {
            double fx = 0, fy = 0;
            int s = S;
            double[] u = U, v = V;
            for (int j = j0; j < j1; j++)
                for (int i = 1; i < Nx; i++)
                {
                    int k = I(i, j);
                    // Entre faces vizinhas em x (atravessa a célula i) e em y (atravessa o canto).
                    if (_juntoU[k] != _juntoU[k + 1])
                    {
                        double q = 0.5 * (u[k] + u[k + 1]);
                        double fluxo = c * q * Face(q, u[k - 1], u[k], u[k + 1], u[k + 2]) - nu * (u[k + 1] - u[k]) + Pressao(i, j);
                        fx += _juntoU[k] ? -fluxo : fluxo;
                    }
                    if (j + 1 < Ny && _juntoU[k] != _juntoU[k + s])
                    {
                        double q = 0.5 * (v[k - 1 + s] + v[k + s]);
                        double fluxo = c * q * Face(q, u[k - s], u[k], u[k + s], u[k + 2 * s]) - nu * (u[k + s] - u[k]);
                        fx += _juntoU[k] ? -fluxo : fluxo;
                    }
                    if (j == 0) continue;
                    if (j + 1 < Ny && _juntoV[k] != _juntoV[k + s])
                    {
                        double q = 0.5 * (v[k] + v[k + s]);
                        double fluxo = c * q * Face(q, v[k - s], v[k], v[k + s], v[k + 2 * s]) - nu * (v[k + s] - v[k]) + Pressao(i, j);
                        fy += _juntoV[k] ? -fluxo : fluxo;
                    }
                    if (i + 1 < Nx && _juntoV[k] != _juntoV[k + 1])
                    {
                        double q = 0.5 * (u[k + 1 - s] + u[k + 1]);
                        double fluxo = c * q * Face(q, v[k - 1], v[k], v[k + 1], v[k + 2]) - nu * (v[k + 1] - v[k]);
                        fy += _juntoV[k] ? -fluxo : fluxo;
                    }
                }
            return (fx * H, fy * H);
        }, (a, b) => a + b);
    }
}
