using System.Numerics;
using System.Runtime.CompilerServices;

namespace NavierStokes.Core;

/// <param name="Gruda">Parede com atrito (o fluido acompanha a parede) ou lisa.</param>
/// <param name="Giro">Velocidade angular da parede.</param>
public readonly record struct ParedeGirante(bool Gruda, double Giro);

/// <summary>
/// Navier-Stokes incompressível num cilindro fechado de raio R e altura H, com simetria em torno do eixo: nada depende do
/// ângulo, mas o fluido gira. Guarda a velocidade radial u, a vertical w e o momento angular Γ = r·v, em malha MAC.
/// Transporte pelo limitador de Koren, SSP-RK2 com projeção em cada estágio e pressão por método direto (cossenos em z,
/// tridiagonal em r), então a divergência fica no nível do arredondamento.
/// </summary>
public sealed class FluidoGirante
{
    public readonly int Nr, Nz;
    public readonly double H;
    /// <summary>A malha é pequena: com mais núcleos que isso, dividir o trabalho custa mais do que rende.</summary>
    public ParallelOptions Nucleos = new() { MaxDegreeOfParallelism = 6 };
    private readonly int _s, _n;
    public double Raio => Nr * H;
    public double Altura => Nz * H;
    public double Viscosidade = 1e-3;
    public ParedeGirante Chao, Teto, Lado;
    public double Tempo { get; private set; }

    /// <summary>u nas faces verticais (r = i·H), w nas horizontais (z = j·H), Γ e pressão nos centros. Índice por <see cref="I"/>.</summary>
    public double[] U, W, Gama;
    public readonly double[] P;
    private double[] _u1, _w1, _g1, _u2, _w2, _g2;
    private readonly double[] _empuxo;
    // Solução direta da pressão
    private readonly double[] _cos, _autovalor, _div, _dobra, _hat, _multInv, _multC;
    private readonly double[] _aR, _cR;

    public int I(int i, int j) => (j + 2) * _s + i + 2;

    /// <param name="nz">Células na altura; precisa ser par.</param>
    public FluidoGirante(int nr, int nz, double altura)
    {
        if (nz % 2 != 0) throw new ArgumentException("O número de células na altura precisa ser par.", nameof(nz));
        Nr = nr; Nz = nz; H = altura / nz; _s = nr + 5; _n = _s * (nz + 5);
        double[] Novo() => new double[_n];
        U = Novo(); W = Novo(); Gama = Novo(); P = Novo(); _empuxo = Novo();
        _u1 = Novo(); _w1 = Novo(); _g1 = Novo(); _u2 = Novo(); _w2 = Novo(); _g2 = Novo();
        _cos = new double[nz * nz]; _autovalor = new double[nz];
        for (int k = 0; k < nz; k++)
        {
            _autovalor[k] = 2 - 2 * Math.Cos(Math.PI * k / nz);
            for (int j = 0; j < nz; j++) _cos[k * nz + j] = Math.Sqrt((k == 0 ? 1.0 : 2.0) / nz) * Math.Cos(Math.PI * k * (j + 0.5) / nz);
        }
        // Laplaciano radial: (r_{i+1}(p_{i+1}−p_i) − r_i(p_i−p_{i−1}))/r_c. Guarda a eliminação de Thomas pronta.
        _aR = new double[nr]; _cR = new double[nr];
        for (int i = 0; i < nr; i++) { _aR[i] = i / (i + 0.5); _cR[i] = i == nr - 1 ? 0 : (i + 1) / (i + 0.5); }
        _div = new double[nr * nz]; _dobra = new double[nr * nz]; _hat = new double[nr * nz]; _multInv = new double[nr * nz]; _multC = new double[nr * nz];
        for (int k = 0; k < nz; k++)
            for (int i = 0; i < nr; i++)
            {
                int q = k * nr + i;
                double b = -(_aR[i] + _cR[i] + _autovalor[k]);
                if (k == 0 && i == nr - 1) b -= 1; // a pressão só é definida a menos de uma constante
                _multInv[q] = 1 / (b - (i > 0 ? _aR[i] * _multC[q - 1] : 0));
                _multC[q] = _cR[i] * _multInv[q];
            }
    }

    /// <summary>Força vertical por unidade de massa, em função de (r, z).</summary>
    public void DefinirEmpuxo(Func<double, double, double> b)
    {
        for (int j = 1; j < Nz; j++)
            for (int i = 0; i < Nr; i++) _empuxo[I(i, j)] = b((i + 0.5) * H, j * H);
    }

    /// <summary>Velocidade de giro v em função de (r, z).</summary>
    public void DefinirGiro(Func<double, double, double> v)
    {
        for (int j = 0; j < Nz; j++)
            for (int i = 0; i < Nr; i++) { double r = (i + 0.5) * H; Gama[I(i, j)] = r * v(r, (j + 0.5) * H); }
    }

    private void Fantasmas(double[] u, double[] w, double[] g)
    {
        double sc = Chao.Gruda ? -1 : 1, st = Teto.Gruda ? -1 : 1, sl = Lado.Gruda ? -1 : 1;
        for (int j = 0; j < Nz; j++)
        {
            int e = I(0, j), d = I(Nr, j);
            u[e] = 0; u[e - 1] = -u[e + 1]; u[e - 2] = -u[e + 2]; g[e - 1] = g[e]; g[e - 2] = g[e + 1];
            u[d] = 0; u[d + 1] = -u[d - 1]; u[d + 2] = -u[d - 2];
            for (int m = 0; m < 2; m++)
            {
                double r1 = (Nr + m + 0.5) * H, r0 = (Nr - m - 0.5) * H, v = g[d - 1 - m];
                g[d + m] = Lado.Gruda ? 2 * Lado.Giro * Raio * Raio - v : v * r1 * r1 / (r0 * r0);
            }
        }
        for (int j = 0; j <= Nz; j++)
        {
            int e = I(0, j), d = I(Nr, j);
            w[e - 1] = w[e]; w[e - 2] = w[e + 1]; w[d] = sl * w[d - 1]; w[d + 1] = sl * w[d - 2];
        }
        for (int i = -2; i <= Nr + 1; i++)
        {
            double r = (i + 0.5) * H, gc = 2 * Chao.Giro * r * r, gt = 2 * Teto.Giro * r * r;
            int b = I(i, 0), t = I(i, Nz);
            w[b] = 0; w[b - _s] = -w[b + _s]; w[b - 2 * _s] = -w[b + 2 * _s];
            w[t] = 0; w[t + _s] = -w[t - _s]; w[t + 2 * _s] = -w[t - 2 * _s];
            for (int m = 0; m < 2; m++)
            {
                int f = b - (m + 1) * _s, x = b + m * _s;
                u[f] = sc * u[x]; g[f] = Chao.Gruda ? gc - g[x] : g[x];
                f = t + m * _s; x = t - (m + 1) * _s;
                u[f] = st * u[x]; g[f] = Teto.Gruda ? gt - g[x] : g[x];
            }
        }
    }

    /// <summary>Valor na face entre c[k−d] e c[k], pelo lado de onde vem o fluido.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static double Face(double[] c, int k, int d, double vel) =>
        vel >= 0 ? Koren(c[k - 2 * d], c[k - d], c[k]) : Koren(c[k + d], c[k], c[k - d]);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static double Koren(double uu, double c, double d)
    {
        double a = c - uu, b = d - c;
        if (a * b <= 0) return c;
        double r = a / b;
        return c + 0.5 * b * Math.Max(0, Math.Min(2 * r, Math.Min((1 + 2 * r) / 3, 2)));
    }

    /// <summary>destino = x0·inicial + (1−x0)·(atual + dt·taxa), depois projeta.</summary>
    private void Estagio(double x0, double dt, double[] u, double[] w, double[] g, double[] du, double[] dw, double[] dg)
    {
        Fantasmas(u, w, g);
        double h = H, nu = Viscosidade / (h * h), x1 = 1 - x0; int s = _s;
        double[] u0 = U, w0 = W, g0 = Gama;
        Parallel.For(0, Nz, Nucleos, j =>
        {
            for (int i = 0; i < Nr; i++)
            {
                int k = I(i, j);
                double rc = i + 0.5, taxa;
                // Momento angular: transporte e atrito em forma de fluxo, r³·d(Γ/r²)/dr
                double ue = i * u[k], ud = (i + 1) * u[k + 1], wb = w[k], wt = w[k + s];
                double conv = (ud * Face(g, k + 1, 1, ud) - ue * Face(g, k, 1, ue)) / rc + wt * Face(g, k + s, s, wt) - wb * Face(g, k, s, wb)
                            - g[k] * ((ud - ue) / rc + wt - wb);
                double Atrito(int f) => f == 0 ? 0 : f * f * (double)f * (g[k - i + f] / ((f + 0.5) * (f + 0.5)) - g[k - i + f - 1] / ((f - 0.5) * (f - 0.5)));
                taxa = -conv / h + nu * ((Atrito(i + 1) - Atrito(i)) / rc + g[k + s] - 2 * g[k] + g[k - s]);
                dg[k] = x0 * g0[k] + x1 * (g[k] + dt * taxa);

                if (i > 0)
                {
                    double ae = 0.5 * ((i - 1) * u[k - 1] + i * u[k]), ad = 0.5 * (i * u[k] + (i + 1) * u[k + 1]);
                    double ab = 0.5 * ((i - 0.5) * w[k - 1] + rc * w[k]), at = 0.5 * ((i - 0.5) * w[k + s - 1] + rc * w[k + s]);
                    conv = (ad * Face(u, k + 1, 1, ad) - ae * Face(u, k, 1, ae) + at * Face(u, k + s, s, at) - ab * Face(u, k, s, ab) - u[k] * (ad - ae + at - ab)) / i;
                    double gm = 0.5 * (g[k - 1] + g[k]), r = i * h;
                    double visc = ((i + 1) * u[k + 1] - i * u[k]) / rc - (i * u[k] - (i - 1) * u[k - 1]) / (i - 0.5) + u[k + s] - 2 * u[k] + u[k - s];
                    du[k] = x0 * u0[k] + x1 * (u[k] + dt * (-conv / h + nu * visc + gm * gm / (r * r * r)));
                }
                if (j > 0)
                {
                    double ae = 0.5 * i * (u[k] + u[k - s]), ad = 0.5 * (i + 1) * (u[k + 1] + u[k + 1 - s]);
                    double ab = 0.5 * rc * (w[k - s] + w[k]), at = 0.5 * rc * (w[k] + w[k + s]);
                    conv = (ad * Face(w, k + 1, 1, ad) - ae * Face(w, k, 1, ae) + at * Face(w, k + s, s, at) - ab * Face(w, k, s, ab) - w[k] * (ad - ae + at - ab)) / rc;
                    double visc = ((i + 1) * (w[k + 1] - w[k]) - i * (w[k] - w[k - 1])) / rc + w[k + s] - 2 * w[k] + w[k - s];
                    dw[k] = x0 * w0[k] + x1 * (w[k] + dt * (-conv / h + nu * visc + _empuxo[k]));
                }
            }
        });
        Projetar(du, dw, x1 * dt);
    }

    private void Projetar(double[] u, double[] w, double dt)
    {
        int nr = Nr, nz = Nz, s = _s, meio = nz / 2;
        double c = H / dt;
        for (int j = 0; j < nz; j++) u[I(0, j)] = u[I(nr, j)] = 0;
        for (int i = 0; i < nr; i++) w[I(i, 0)] = w[I(i, nz)] = 0;
        Parallel.For(0, nz, Nucleos, j =>
        {
            for (int i = 0; i < nr; i++)
            {
                int k = I(i, j);
                _div[j * nr + i] = c * (((i + 1) * u[k + 1] - i * u[k]) / (i + 0.5) + w[k + s] - w[k]);
            }
        });
        Parallel.For(0, meio, Nucleos, j =>
        {
            for (int i = 0; i < nr; i++)
            {
                double a = _div[j * nr + i], b = _div[(nz - 1 - j) * nr + i];
                _dobra[j * nr + i] = a + b; _dobra[(meio + j) * nr + i] = a - b;
            }
        });
        Parallel.For(0, nz, Nucleos, k =>
        {
            var linha = _hat.AsSpan(k * nr, nr);
            linha.Clear();
            // O cosseno k é par ou ímpar em relação ao meio da altura: metade das somas basta.
            for (int j = 0, par = k % 2 * meio; j < meio; j++) Somar(linha, _dobra.AsSpan((par + j) * nr, nr), _cos[k * nz + j]);
            int q = k * nr;
            for (int i = 0; i < nr; i++) _hat[q + i] = (_hat[q + i] - (i > 0 ? _aR[i] * _hat[q + i - 1] : 0)) * _multInv[q + i];
            for (int i = nr - 2; i >= 0; i--) _hat[q + i] -= _multC[q + i] * _hat[q + i + 1];
        });
        Parallel.For(0, meio, Nucleos, j =>
        {
            Span<double> pares = _dobra.AsSpan(j * nr, nr), impares = _dobra.AsSpan((meio + j) * nr, nr);
            pares.Clear(); impares.Clear();
            for (int k = 0; k < nz; k += 2)
            {
                Somar(pares, _hat.AsSpan(k * nr, nr), _cos[k * nz + j]);
                Somar(impares, _hat.AsSpan((k + 1) * nr, nr), _cos[(k + 1) * nz + j]);
            }
            int b = I(0, j), t = I(0, nz - 1 - j);
            for (int i = 0; i < nr; i++) { P[b + i] = pares[i] + impares[i]; P[t + i] = pares[i] - impares[i]; }
        });
        Parallel.For(0, nz, Nucleos, j =>
        {
            for (int i = 0; i < nr; i++)
            {
                int k = I(i, j);
                if (i > 0) u[k] -= (P[k] - P[k - 1]) / c;
                if (j > 0) w[k] -= (P[k] - P[k - s]) / c;
            }
        });
    }

    private static void Somar(Span<double> destino, ReadOnlySpan<double> x, double a)
    {
        int i = 0, n = Vector<double>.Count;
        var va = new Vector<double>(a);
        for (; i <= destino.Length - n; i += n) (new Vector<double>(destino[i..]) + va * new Vector<double>(x[i..])).CopyTo(destino[i..]);
        for (; i < destino.Length; i++) destino[i] += a * x[i];
    }

    public double PassoEstavel()
    {
        double m = 1e-6;
        for (int j = 0; j < Nz; j++)
            for (int i = 0; i < Nr; i++) { int k = I(i, j); m = Math.Max(m, Math.Abs(U[k]) + Math.Abs(W[k])); }
        // Junto ao eixo a difusão do giro é cerca de três vezes mais rígida do que longe dele; daí o fator 0,08.
        return Math.Min(Math.Min(0.8 * H / m, 0.08 * H * H / Viscosidade), 0.05);
    }

    public void Passo(double dtMax = double.PositiveInfinity)
    {
        double dt = Math.Min(PassoEstavel(), dtMax);
        Estagio(0, dt, U, W, Gama, _u1, _w1, _g1);
        Estagio(0.5, dt, _u1, _w1, _g1, _u2, _w2, _g2);
        (U, _u2) = (_u2, U); (W, _w2) = (_w2, W); (Gama, _g2) = (_g2, Gama);
        Tempo += dt;
    }

    public double DivergenciaMaxima()
    {
        double m = 0;
        for (int j = 0; j < Nz; j++)
            for (int i = 0; i < Nr; i++)
            {
                int k = I(i, j);
                m = Math.Max(m, Math.Abs(((i + 1) * U[k + 1] - i * U[k]) / (i + 0.5) + W[k + _s] - W[k]) / H);
            }
        return m;
    }

    /// <summary>Velocidade vertical média das células junto ao eixo, na altura j·H.</summary>
    public double NoEixo(int j) => (9 * W[I(0, j)] - W[I(1, j)]) / 8;
}
