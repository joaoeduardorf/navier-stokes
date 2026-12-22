using System.Numerics;
using System.Runtime.InteropServices;

namespace NavierStokes.Core;

/// <summary>FFT complexa 3D (radix-2) sobre vetores separados de parte real e imaginária, índice = (z·N + y)·N + x.</summary>
public sealed class Fft3D
{
    public readonly int N;
    private readonly int[] _rev;
    private readonly double[] _cos, _sen;

    public Fft3D(int n)
    {
        if (!BitOperations.IsPow2(n)) throw new ArgumentException("N precisa ser potência de 2.", nameof(n));
        N = n;
        int bits = BitOperations.Log2((uint)n);
        _rev = new int[n]; _cos = new double[n / 2]; _sen = new double[n / 2];
        for (int i = 0; i < n; i++)
            for (int b = 0; b < bits; b++) if ((i >> b & 1) != 0) _rev[i] |= 1 << (bits - 1 - b);
        for (int i = 0; i < n / 2; i++) (_sen[i], _cos[i]) = Math.SinCos(2 * Math.PI * i / n);
    }

    /// <summary>Direta (e^−ikx, normalizada por 1/N³) ou inversa (e^+ikx, sem normalização).</summary>
    public void Transformar(double[] re, double[] im, bool inversa)
    {
        double sinal = inversa ? 1 : -1;
        int n = N;
        Parallel.For(0, n, z =>
        {
            int plano = z * n * n;
            for (int y = 0; y < n; y++) Linha(re.AsSpan(plano + y * n, n), im.AsSpan(plano + y * n, n), sinal);
            Colunas(re, im, plano, n, sinal);
        });
        Parallel.For(0, n, y => Colunas(re, im, y * n, n * n, sinal));
        if (inversa) return;
        double e = 1.0 / ((double)n * n * n);
        Parallel.For(0, n, z =>
        {
            for (int k = z * n * n; k < (z + 1) * n * n; k++) { re[k] *= e; im[k] *= e; }
        });
    }

    private void Linha(Span<double> re, Span<double> im, double sinal)
    {
        int n = N;
        for (int i = 0; i < n; i++)
        {
            int j = _rev[i];
            if (j > i) { (re[i], re[j]) = (re[j], re[i]); (im[i], im[j]) = (im[j], im[i]); }
        }
        for (int m = 1; m < n; m *= 2)
            for (int g = 0; g < n; g += 2 * m)
                for (int k = 0; k < m; k++)
                {
                    double c = _cos[k * (n / (2 * m))], s = sinal * _sen[k * (n / (2 * m))];
                    int a = g + k, b = a + m;
                    double tr = c * re[b] - s * im[b], ti = c * im[b] + s * re[b];
                    re[b] = re[a] - tr; im[b] = im[a] - ti; re[a] += tr; im[a] += ti;
                }
    }

    /// <summary>N transformadas simultâneas: a borboleta atua sobre linhas inteiras, o que permite SIMD.</summary>
    private void Colunas(double[] re, double[] im, int inicio, int passo, double sinal)
    {
        int n = N;
        for (int i = 0; i < n; i++)
        {
            int j = _rev[i];
            if (j <= i) continue;
            Trocar(re.AsSpan(inicio + i * passo, n), re.AsSpan(inicio + j * passo, n));
            Trocar(im.AsSpan(inicio + i * passo, n), im.AsSpan(inicio + j * passo, n));
        }
        for (int m = 1; m < n; m *= 2)
            for (int g = 0; g < n; g += 2 * m)
                for (int k = 0; k < m; k++)
                {
                    int t = k * (n / (2 * m)), a = inicio + (g + k) * passo, b = a + m * passo;
                    Borboleta(re.AsSpan(a, n), im.AsSpan(a, n), re.AsSpan(b, n), im.AsSpan(b, n), _cos[t], sinal * _sen[t]);
                }
    }

    private static void Trocar(Span<double> a, Span<double> b)
    {
        for (int i = 0; i < a.Length; i++) (a[i], b[i]) = (b[i], a[i]);
    }

    private static void Borboleta(Span<double> ar, Span<double> ai, Span<double> br, Span<double> bi, double c, double s)
    {
        // N é potência de 2 e ≥ 16, logo sempre múltiplo do tamanho do vetor SIMD.
        var var_ = MemoryMarshal.Cast<double, Vector<double>>(ar); var vai = MemoryMarshal.Cast<double, Vector<double>>(ai);
        var vbr = MemoryMarshal.Cast<double, Vector<double>>(br); var vbi = MemoryMarshal.Cast<double, Vector<double>>(bi);
        var vc = new Vector<double>(c); var vs = new Vector<double>(s);
        for (int i = 0; i < var_.Length; i++)
        {
            var tr = vc * vbr[i] - vs * vbi[i]; var ti = vc * vbi[i] + vs * vbr[i];
            vbr[i] = var_[i] - tr; vbi[i] = vai[i] - ti; var_[i] += tr; vai[i] += ti;
        }
    }
}
