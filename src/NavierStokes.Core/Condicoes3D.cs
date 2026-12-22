namespace NavierStokes.Core;

/// <summary>
/// Um começo para a simulação 3D no cubo periódico de lado 2π.
/// Reynolds infinito significa sem viscosidade (Euler).
/// </summary>
public sealed record Condicao3D(string Nome, string Descricao, double TempoFinal, Func<int, double, Fluido3D> Criar)
{
    private const double Pi = Math.PI, Volta = 2 * Math.PI;
    private const double Circulacao = 5; // Γ dos filamentos; o Reynolds deles é Γ/ν
    private const double Nucleo = 0.3;   // desvio-padrão da espessura do filamento

    public static readonly IReadOnlyList<Condicao3D> Todas =
    [
        new("Vórtice de Taylor-Green",
            "Redemoinhos alternados que começam lisos e se quebram em outros cada vez menores. É o caso de teste mais usado em turbulência.",
            10, (n, re) => Fluido3D.TaylorGreen(n, 1 / re)),

        new("Tubos antiparalelos",
            "Dois tubos girando em sentidos opostos se atraem, se esticam e se reconectam. Foi um dos principais candidatos a singularidade nas simulações dos anos 1990.",
            8, (n, re) => Filamentos(n, re, Tubo(-1), Tubo(1))),

        new("Anéis em colisão",
            "Dois anéis de fumaça batem de frente. Eles se achatam, crescem para os lados e afinam: o esticamento dos vórtices à vista.",
            6, (n, re) => Filamentos(n, re, Anel(-1), Anel(1))),

        new("Nó de trevo",
            "Um único tubo amarrado num nó. Sem viscosidade o nó não pode se desfazer; com ela, o tubo se corta e se religa.",
            5, (n, re) => Filamentos(n, re, Trevo)),

        new("Kida-Pelz",
            "Um escoamento muito simétrico, em que os vórtices se apertam em torno de um ponto. A simetria foi escolhida para favorecer uma singularidade.",
            4, (n, re) => KidaPelz(n, 1 / re)),
    ];

    private static Fluido3D Filamentos(int n, double re, params Func<double, (double, double, double)>[] curvas)
    {
        var f = new Fluido3D(n, Circulacao / re);
        f.DefinirFilamentos(Circulacao, Nucleo, curvas);
        return f;
    }

    /// <summary>
    /// Tubo ao longo de y. O par sobe, e a ondulação é a que cresce na instabilidade de Crow: no meio do cubo os tubos
    /// ficam mais próximos e mais altos, e é ali que vão se tocar.
    /// </summary>
    private static Func<double, (double, double, double)> Tubo(int lado) => s =>
    {
        double onda = 0.35 * Math.Cos(Volta * s);
        return (Pi + lado * (0.75 + onda), Pi + lado * Volta * (s - 0.5), Pi - 1.6 - onda);
    };

    /// <summary>Anel horizontal. Uma ondulação pequena e diferente em cada um quebra a simetria perfeita.</summary>
    private static Func<double, (double, double, double)> Anel(int lado) => s =>
    {
        double a = Volta * s, r = 0.9 + 0.03 * Math.Cos(5 * a + lado);
        return (Pi + r * Math.Cos(a), Pi - lado * r * Math.Sin(a), Pi + lado * 0.9);
    };

    private static (double, double, double) Trevo(double s)
    {
        double a = Volta * s, r = 0.5 * (2 + Math.Cos(3 * a));
        return (Pi + r * Math.Cos(2 * a), Pi + r * Math.Sin(2 * a), Pi - 1.6 - 0.5 * Math.Sin(3 * a));
    }

    private static Fluido3D KidaPelz(int n, double viscosidade)
    {
        static double Comp(double a, double b, double c) => Math.Sin(a) * (Math.Cos(3 * b) * Math.Cos(c) - Math.Cos(b) * Math.Cos(3 * c));
        var f = new Fluido3D(n, viscosidade);
        f.Definir((x, y, z) => (Comp(x, y, z), Comp(y, z, x), Comp(z, x, y)));
        return f;
    }
}
