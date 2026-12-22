namespace NavierStokes.Core;

/// <summary>Laço paralelo em blocos; roda em série quando o trabalho é pequeno demais para compensar.</summary>
internal static class Paralelo
{
    private static readonly int MaxBlocos = Math.Clamp(Environment.ProcessorCount / 2, 1, 8);

    public static void Linhas(int n, int custoPorLinha, Action<int, int> corpo)
    {
        int blocos = Math.Min(MaxBlocos, Math.Min(n, n * custoPorLinha / 8000));
        if (blocos <= 1) { corpo(0, n); return; }
        Parallel.For(0, blocos, b => corpo(n * b / blocos, n * (b + 1) / blocos));
    }
}
