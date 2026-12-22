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

    /// <summary>Como <see cref="Linhas"/>, mas cada bloco devolve um par de valores, combinados em ordem fixa.</summary>
    public static (double, double) Reduzir(int n, int custoPorLinha, Func<int, int, (double, double)> corpo, Func<double, double, double> juntar)
    {
        int blocos = Math.Clamp(n * custoPorLinha / 8000, 1, Math.Min(MaxBlocos, n));
        var parciais = new (double A, double B)[blocos];
        Parallel.For(0, blocos, b => parciais[b] = corpo(n * b / blocos, n * (b + 1) / blocos));
        var r = parciais[0];
        for (int b = 1; b < blocos; b++) r = (juntar(r.A, parciais[b].A), juntar(r.B, parciais[b].B));
        return r;
    }
}
