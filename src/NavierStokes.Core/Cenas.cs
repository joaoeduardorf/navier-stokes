namespace NavierStokes.Core;

/// <summary>
/// Um experimento 2D pronto: geometria, contornos, estado inicial e a definição do seu número de Reynolds.
/// Nas cenas térmicas, os campos Re guardam o número de Rayleigh. ReComparar é o valor sugerido para a segunda simulação de uma comparação.
/// </summary>
public sealed record Cena(
    string Nome, string OQueVer, string Experimente,
    double ReInicial, double ReComparar, double ReMin, double ReMax,
    double Comprimento, bool Aerodinamica, Func<int, Fluido2D> Criar)
{
    /// <summary>A cena é uma asa cujo ângulo de ataque pode mudar durante a simulação.</summary>
    public bool ComAngulo { get; init; }

    /// <summary>
    /// O movimento vem do calor. No lugar do Reynolds, quem manda é o número de Rayleigh: empuxo contra viscosidade e difusão.
    /// </summary>
    public bool Termica { get; init; }
    public string NomeControle => Termica ? "Rayleigh" : "Reynolds";
    public string SiglaControle => Termica ? "Ra" : "Re";

    private const double PrandtlAr = 0.71;

    /// <summary>A velocidade de referência é 1 em todas as cenas, então ν = L / Re; nas térmicas, ν = √(Pr / Ra).</summary>
    public double ViscosidadePara(double re) => Termica ? Math.Sqrt(PrandtlAr / re) : Comprimento / re;

    private static readonly (double, double, double) Petroleo = (0.05, 0.42, 0.55), Ambar = (0.96, 0.65, 0.14),
        Coral = (0.88, 0.30, 0.22), Areia = (0.93, 0.89, 0.78), Noite = (0.05, 0.09, 0.14);

    private static (double, double, double) Faixas(double y)
    {
        (double, double, double)[] c = [Noite, Petroleo, Areia, Ambar, Coral];
        return c[(int)(y * 20) % c.Length];
    }

    private static Fluido2D Tunel(int ny, double razao, bool liso, Func<double, double, double> distancia)
    {
        var f = new Fluido2D((int)(ny * razao), ny, 1, Lateral.EntradaSaida, liso) { CorantePorAltura = Faixas };
        f.DefinirSolidos(distancia);
        // Um sopro assimétrico no começo quebra a simetria perfeita, que o computador manteria por muito tempo.
        f.DefinirVelocidade((_, _) => 1, (x, y) => 0.15 * Math.Exp(-(Math.Pow(x - 0.9, 2) + Math.Pow(y - 0.5, 2)) / 0.02));
        PintarTudo(f, (_, y) => Faixas(y));
        return f;
    }

    private static void PintarTudo(Fluido2D f, Func<double, double, (double, double, double)> cor)
    {
        // Só é chamado ao criar a cena, antes de qualquer envio à GPU.
        for (int j = 0; j < f.Ny; j++)
            for (int i = 0; i < f.Nx; i++)
            {
                if (f.Solido(i, j)) continue;
                int k = f.I(i, j);
                (f.Corante[0][k], f.Corante[1][k], f.Corante[2][k]) = cor((i + 0.5) * f.H, (j + 0.5) * f.H);
            }
    }

    public const double DiametroCilindro = 0.15;

    // NACA 0015 inclinado em torno do quarto de corda. A corda é curta para as paredes do túnel interferirem pouco.
    private const double Corda = 0.35, CentroX = 0.55, CentroY = 0.5;
    public const double AnguloInicial = 14, AnguloMinimo = -10, AnguloMaximo = 30;

    private static double MeiaEspessura(double s) =>
        0.75 * (0.2969 * Math.Sqrt(s) - 0.1260 * s - 0.3516 * s * s + 0.2843 * s * s * s - 0.1015 * s * s * s * s);

    /// <summary>Contorno superior em coordenadas da corda; pontos mais densos no nariz, onde a curva é fechada.</summary>
    private static readonly (double S, double N)[] Dorso =
        [.. Enumerable.Range(0, 81).Select(k => { double s = Math.Pow(k / 80.0, 2); return (s, MeiaEspessura(s)); }), (1.0, 0.0)];

    /// <summary>Distância do ponto à asa com o ângulo de ataque dado, em graus.</summary>
    public static Func<double, double, double> Asa(double angulo)
    {
        var (se, co) = Math.SinCos(angulo * Math.PI / 180);
        return (x, y) => DistanciaAerofolio(x, y, co, se);
    }

    private static double DistanciaAerofolio(double x, double y, double co, double se)
    {
        double dx = x - CentroX, dy = y - CentroY;
        double s = (dx * co - dy * se) / Corda + 0.25, n = Math.Abs(dx * se + dy * co) / Corda; // o perfil é simétrico
        if (s < -0.3 || s > 1.3 || n > 0.4) return 0.05; // longe: basta saber que é fluido
        double menor = double.MaxValue;
        for (int k = 1; k < Dorso.Length; k++)
        {
            double ex = Dorso[k].S - Dorso[k - 1].S, ey = Dorso[k].N - Dorso[k - 1].N, px = s - Dorso[k - 1].S, py = n - Dorso[k - 1].N;
            double t = Math.Clamp((px * ex + py * ey) / (ex * ex + ey * ey), 0, 1);
            menor = Math.Min(menor, Math.Pow(px - t * ex, 2) + Math.Pow(py - t * ey, 2));
        }
        bool dentro = s is > 0 and < 1 && n < MeiaEspessura(s);
        return (dentro ? -1 : 1) * Math.Sqrt(menor) * Corda;
    }

    public static readonly IReadOnlyList<Cena> Todas =
    [
        new("Cilindro no vento",
            "O fluido contorna o cilindro. Acima de Re ≈ 47 a esteira deixa de ser estável e solta vórtices alternados: a rua de von Kármán.",
            "Leve o Reynolds de 20 até 200 e veja a oscilação da sustentação nascer sozinha.",
            150, 30, 10, 3000, DiametroCilindro, true,
            ny => Tunel(ny, 2.5, true, (x, y) => Math.Sqrt(Math.Pow(x - 0.55, 2) + Math.Pow(y - 0.5, 2)) - DiametroCilindro / 2)),

        new("Asa inclinada",
            "Com o ângulo, o ar descola do dorso da asa. Num avião isso derruba a sustentação de repente: é o estol. Aqui, com Re baixo, ela só fica bem abaixo da teoria, e o arrasto dispara.",
            "Veja a pressão e aumente o ângulo: a baixa pressão no dorso é o que ergue a asa. Depois clique em Varrer ângulos.",
            1500, 100, 50, 5000, Corda, true, ny => Tunel(ny, 2.5, true, Asa(AnguloInicial))) { ComAngulo = true },

        new("Degrau",
            "O canal se abre de repente. A corrente não acompanha a quina e deixa uma bolha girando atrás do degrau.",
            "A bolha cresce com o Reynolds. Meça até onde ela vai com a sonda do mouse.",
            300, 75, 20, 3000, 0.5, false, ny => Tunel(ny, 3, false, (x, y) => Math.Max(x - 0.6, y - 0.5))),

        new("Cavidade com tampa",
            "Caixa fechada cuja tampa desliza para a direita. É o teste clássico de códigos de fluidos: um grande vórtice e outros menores nos cantos.",
            "Ligue a comparação, iguale os Reynolds e tire a convecção de B: sem ela, o vórtice fica simétrico (escoamento de Stokes).",
            1000, 100, 10, 10000, 1, false,
            ny =>
            {
                var f = new Fluido2D(ny, ny, 1, Lateral.Parede, false) { VelocidadeTampa = 1 };
                PintarTudo(f, (_, y) => Faixas(y));
                return f;
            }),

        new("Kelvin-Helmholtz",
            "Duas correntes opostas deslizam uma sobre a outra. A menor ondulação cresce e se enrola, como em nuvens e nas faixas de Júpiter.",
            "Com Re baixo a viscosidade apaga a instabilidade antes que ela enrole.",
            10000, 500, 100, 50000, 1, false,
            ny =>
            {
                var f = new Fluido2D(ny * 2, ny, 1, Lateral.Periodica, true);
                f.DefinirVelocidade((_, y) => Math.Tanh((y - 0.5) / 0.03),
                    (x, y) => (0.03 * Math.Sin(3 * Math.PI * x) + 0.015 * Math.Sin(2 * Math.PI * x + 1)) * Math.Exp(-Math.Pow((y - 0.5) / 0.1, 2)));
                PintarTudo(f, (_, y) => y > 0.5 ? (y > 0.62 ? Petroleo : Areia) : (y < 0.38 ? Coral : Ambar));
                return f;
            }),

        new("Caixa livre",
            "Um tanque fechado com um par de vórtices que avança até bater na parede. Depois é com você.",
            "Arraste o mouse para mexer o fluido e use o botão direito para desenhar obstáculos.",
            2000, 200, 50, 20000, 1, false,
            ny =>
            {
                var f = new Fluido2D(ny * 2, ny, 1, Lateral.Parede, false);
                const double r = 0.09;
                double Psi(double x, double y) => -0.16 * (Math.Exp(-(Math.Pow(x - 0.4, 2) + Math.Pow(y - 0.58, 2)) / (r * r))
                                                       - Math.Exp(-(Math.Pow(x - 0.4, 2) + Math.Pow(y - 0.42, 2)) / (r * r)));
                const double e = 1e-4;
                f.DefinirVelocidade((x, y) => -(Psi(x, y + e) - Psi(x, y - e)) / (2 * e), (x, y) => (Psi(x + e, y) - Psi(x - e, y)) / (2 * e));
                PintarTudo(f, (x, y) => Math.Pow(x - 0.4, 2) + Math.Pow(y - 0.58, 2) < 0.012 ? Ambar
                                      : Math.Pow(x - 0.4, 2) + Math.Pow(y - 0.42, 2) < 0.012 ? Coral : Noite);
                return f;
            }),

        new("Aquecido por baixo",
            "Piso quente, teto frio. O fluido quente sobe, o frio desce e se formam células de convecção, como numa panela e na atmosfera.",
            "Abaixo de Ra 1.708 o calor só se difunde e nada se move. Compare Ra 10.000, com rolos estáveis, com Ra 1.000.000.",
            1e6, 1e4, 1e3, 1e7, 1, false,
            ny =>
            {
                var f = new Fluido2D(ny * 3, ny, 1, Lateral.Periodica, false) { ComCalor = true, Prandtl = PrandtlAr };
                // Ondulações de vários tamanhos, para o próprio fluido escolher quais crescem.
                f.DefinirTemperatura((x, y) => 1 - y + Math.Sin(Math.PI * y) *
                    Enumerable.Range(1, 6).Sum(m => 0.02 * Math.Cos(2 * Math.PI * m * x / 3 + 2.4 * m * m)));
                PintarTudo(f, (_, y) => Faixas(y));
                return f;
            }) { Termica = true },
    ];
}

/// <summary>Mede a frequência de um sinal oscilante pelos cruzamentos ascendentes da média.</summary>
public sealed class Frequencimetro
{
    private readonly Queue<double> _cruzamentos = new();
    private double _tAnt, _xAnt, _media, _amp;
    private bool _iniciado;

    public double? Frequencia { get; private set; }

    public void Amostra(double t, double x)
    {
        if (!_iniciado) { _iniciado = true; _tAnt = t; _media = x; _xAnt = 0; return; }
        double dt = t - _tAnt;
        _media += (x - _media) * Math.Min(1, dt / 2);
        double y = x - _media;
        _amp = Math.Max(Math.Abs(y), _amp * Math.Exp(-dt / 3));
        if (_xAnt < 0 && y >= 0 && _amp > 0.01)
        {
            _cruzamentos.Enqueue(_tAnt + dt * -_xAnt / (y - _xAnt));
            while (_cruzamentos.Count > 6) _cruzamentos.Dequeue();
        }
        if (_amp <= 0.01) _cruzamentos.Clear();
        Frequencia = _cruzamentos.Count >= 4 ? (_cruzamentos.Count - 1) / (_cruzamentos.Last() - _cruzamentos.Peek()) : null;
        _tAnt = t; _xAnt = y;
    }
}
