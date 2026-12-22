using System.Numerics;

namespace NavierStokes.Core;

/// <summary>
/// Resolve a equação de Poisson da pressão: soma_faces c·(p − p_vizinho) = b.
/// Gradiente conjugado pré-condicionado por um ciclo V de multigrid.
/// O coeficiente de cada face é a fração dela aberta ao fluido (0 = parede); a saída do túnel usa p = 0 na célula fantasma.
/// </summary>
public sealed class SolverPressao
{
    private sealed class Nivel
    {
        public readonly int Nx, Ny, S;
        public readonly double[] X, B, Leste, Norte, InvDiag;
        public Nivel(int nx, int ny)
        {
            Nx = nx; Ny = ny; S = nx + 2;
            int n = S * (ny + 2);
            X = new double[n]; B = new double[n];
            Leste = new double[n]; Norte = new double[n]; InvDiag = new double[n];
        }
        public int I(int i, int j) => (j + 1) * S + i + 1;
    }

    private readonly List<Nivel> _niveis = [];
    private readonly bool _periodicoX;
    private readonly double[] _r, _d, _q;

    /// <summary>Solução; mantida entre chamadas para servir de chute inicial.</summary>
    public double[] P { get; }
    /// <summary>Lado direito.</summary>
    public double[] B { get; }
    public int UltimasIteracoes { get; private set; }

    public SolverPressao(int nx, int ny, bool periodicoX)
    {
        _periodicoX = periodicoX;
        int x = nx, y = ny;
        _niveis.Add(new Nivel(x, y));
        while (x % 2 == 0 && y % 2 == 0 && Math.Min(x, y) > 4)
        {
            x /= 2; y /= 2;
            _niveis.Add(new Nivel(x, y));
        }
        int n = _niveis[0].X.Length;
        P = new double[n]; B = new double[n];
        _r = new double[n]; _d = new double[n]; _q = new double[n];
    }

    // ───────────── Acesso para o acelerador de GPU ─────────────

    internal IEnumerable<(int Nx, int Ny)> Tamanhos => _niveis.Select(n => (n.Nx, n.Ny));

    /// <param name="campo">0 leste, 1 norte, 2 inverso da diagonal.</param>
    internal double[] Coeficientes(int nivel, int campo) => campo switch { 0 => _niveis[nivel].Leste, 1 => _niveis[nivel].Norte, _ => _niveis[nivel].InvDiag };

    /// <summary>Atualiza as bordas periódicas e, se o domínio é fechado e a média cresceu demais, a remove. Devolve se removeu.</summary>
    internal bool CentrarPressao(bool fechado)
    {
        var n = _niveis[0];
        double soma = 0; int celulas = 0;
        if (fechado)
            for (int j = 0; j < n.Ny; j++)
                for (int i = 0; i < n.Nx; i++) if (n.InvDiag[n.I(i, j)] != 0) { soma += P[n.I(i, j)]; celulas++; }
        double media = celulas > 0 ? soma / celulas : 0;
        bool remover = Math.Abs(media) > 0.5;
        if (remover)
            for (int j = 0; j < n.Ny; j++)
                for (int i = 0; i < n.Nx; i++) if (n.InvDiag[n.I(i, j)] != 0) P[n.I(i, j)] -= media;
        Fantasmas(n, P);
        return remover;
    }

    public int Indice(int i, int j) => _niveis[0].I(i, j);
    public int Passo => _niveis[0].S;

    /// <param name="faceX">Fração aberta da face entre as células (i−1, j) e (i, j); i de 0 a nx.</param>
    /// <param name="faceY">Fração aberta da face entre as células (i, j−1) e (i, j); j de 0 a ny.</param>
    public void DefinirFaces(Func<int, int, double> faceX, Func<int, int, double> faceY)
    {
        var f = _niveis[0];
        for (int j = 0; j < f.Ny; j++)
            for (int i = 0; i <= f.Nx; i++) f.Leste[f.I(i - 1, j)] = faceX(i, j);
        for (int j = 0; j <= f.Ny; j++)
            for (int i = 0; i < f.Nx; i++) f.Norte[f.I(i, j - 1)] = faceY(i, j);
        Diagonal(f);

        // Malhas grossas: agregação 2×2 (PᵀAP) com fator 1/2, que corrige a rigidez excessiva da injeção constante.
        for (int l = 1; l < _niveis.Count; l++)
        {
            Nivel a = _niveis[l - 1], c = _niveis[l];
            for (int j = 0; j < c.Ny; j++)
                for (int i = -1; i < c.Nx; i++)
                    c.Leste[c.I(i, j)] = 0.5 * (a.Leste[a.I(2 * i + 1, 2 * j)] + a.Leste[a.I(2 * i + 1, 2 * j + 1)]);
            if (!_periodicoX)
            {
                // Na saída, p = 0 fica a 1 célula fina do último centro. Vista da malha grossa, essa distância
                // é (2^l + 1)/2 células finas, e o coeficiente é 2^l dividido por ela.
                double r = 1 << l, coef = r / ((r + 1) / 2), anterior = r / 2 / ((r / 2 + 1) / 2);
                for (int j = 0; j < c.Ny; j++) c.Leste[c.I(c.Nx - 1, j)] *= coef / anterior;
            }
            for (int j = -1; j < c.Ny; j++)
                for (int i = 0; i < c.Nx; i++)
                    c.Norte[c.I(i, j)] = 0.5 * (a.Norte[a.I(2 * i, 2 * j + 1)] + a.Norte[a.I(2 * i + 1, 2 * j + 1)]);
            Diagonal(c);
        }
    }

    private static void Diagonal(Nivel n)
    {
        for (int j = 0; j < n.Ny; j++)
            for (int i = 0; i < n.Nx; i++)
            {
                int k = n.I(i, j);
                double d = n.Leste[k] + n.Leste[k - 1] + n.Norte[k] + n.Norte[k - n.S];
                n.InvDiag[k] = d > 0 ? 1 / d : 0;
            }
    }

    private void Fantasmas(Nivel n, double[] x)
    {
        if (!_periodicoX) return;
        for (int j = 0; j < n.Ny; j++)
        {
            x[n.I(-1, j)] = x[n.I(n.Nx - 1, j)];
            x[n.I(n.Nx, j)] = x[n.I(0, j)];
        }
    }

    private void Suavizar(Nivel n, int cor)
    {
        double[] x = n.X, b = n.B, e = n.Leste, t = n.Norte, inv = n.InvDiag;
        int s = n.S;
        Fantasmas(n, x);
        Paralelo.Linhas(n.Ny, n.Nx / 2, (j0, j1) =>
        {
            for (int j = j0; j < j1; j++)
            {
                int fim = n.I(n.Nx, j);
                for (int k = n.I((j + cor) & 1, j); k < fim; k += 2)
                    x[k] = (b[k] + e[k] * x[k + 1] + e[k - 1] * x[k - 1] + t[k] * x[k + s] + t[k - s] * x[k - s]) * inv[k];
            }
        });
    }

    private void CicloV(int l)
    {
        var n = _niveis[l];
        Array.Clear(n.X);
        if (l == _niveis.Count - 1)
        {
            for (int s = 0; s < 6; s++) { Suavizar(n, 0); Suavizar(n, 1); Suavizar(n, 1); Suavizar(n, 0); }
            return;
        }
        Suavizar(n, 0); Suavizar(n, 1);
        Fantasmas(n, n.X);
        var c = _niveis[l + 1];
        Paralelo.Linhas(c.Ny, c.Nx * 4, (j0, j1) =>
        {
            for (int j = j0; j < j1; j++)
                for (int i = 0; i < c.Nx; i++)
                {
                    int k = n.I(2 * i, 2 * j);
                    c.B[c.I(i, j)] = Residuo(n, k) + Residuo(n, k + 1) + Residuo(n, k + n.S) + Residuo(n, k + n.S + 1);
                }
        });
        CicloV(l + 1);
        Paralelo.Linhas(n.Ny, n.Nx, (j0, j1) =>
        {
            for (int j = j0; j < j1; j++)
                for (int i = 0; i < n.Nx; i++) n.X[n.I(i, j)] += c.X[c.I(i >> 1, j >> 1)];
        });
        Suavizar(n, 1); Suavizar(n, 0);
    }

    private static double Residuo(Nivel n, int k) => n.InvDiag[k] == 0 ? 0 : n.B[k] - Aplicar(n, n.X, k);

    private static double Aplicar(Nivel n, double[] x, int k)
    {
        int s = n.S;
        return n.Leste[k] * (x[k] - x[k + 1]) + n.Leste[k - 1] * (x[k] - x[k - 1])
             + n.Norte[k] * (x[k] - x[k + s]) + n.Norte[k - s] * (x[k] - x[k - s]);
    }

    private static double Produto(double[] a, double[] b)
    {
        int w = Vector<double>.Count, k = 0;
        var s = Vector<double>.Zero;
        for (; k <= a.Length - w; k += w) s += new Vector<double>(a, k) * new Vector<double>(b, k);
        double r = Vector.Sum(s);
        for (; k < a.Length; k++) r += a[k] * b[k];
        return r;
    }

    private static double Maximo(double[] a)
    {
        int w = Vector<double>.Count, k = 0;
        var s = Vector<double>.Zero;
        for (; k <= a.Length - w; k += w) s = Vector.Max(s, Vector.Abs(new Vector<double>(a, k)));
        double m = 0;
        for (int i = 0; i < w; i++) m = Math.Max(m, s[i]);
        for (; k < a.Length; k++) m = Math.Max(m, Math.Abs(a[k]));
        return m;
    }

    /// <summary>y = α·x + β·y</summary>
    private static void Combinar(double alfa, double[] x, double beta, double[] y)
    {
        int w = Vector<double>.Count, k = 0;
        var va = new Vector<double>(alfa); var vb = new Vector<double>(beta);
        for (; k <= x.Length - w; k += w) (va * new Vector<double>(x, k) + vb * new Vector<double>(y, k)).CopyTo(y, k);
        for (; k < x.Length; k++) y[k] = alfa * x[k] + beta * y[k];
    }

    private void PreCondicionar()
    {
        var n = _niveis[0];
        Array.Copy(_r, n.B, _r.Length);
        CicloV(0);
    }

    public void Resolver(double tolerancia, int maxIter = 60)
    {
        var n = _niveis[0];
        double[] z = n.X;
        Fantasmas(n, P);
        Paralelo.Linhas(n.Ny, n.Nx * 2, (j0, j1) =>
        {
            for (int j = j0; j < j1; j++)
                for (int i = 0; i < n.Nx; i++)
                {
                    int k = n.I(i, j);
                    _r[k] = n.InvDiag[k] == 0 ? 0 : B[k] - Aplicar(n, P, k);
                }
        });
        UltimasIteracoes = 0;
        if (Maximo(_r) <= tolerancia) { Fantasmas(n, P); return; }

        PreCondicionar();
        LimparBordas(n, z);
        Array.Copy(z, _d, z.Length);
        double rz = Produto(_r, z);
        for (int it = 1; it <= maxIter; it++)
        {
            Fantasmas(n, _d);
            Paralelo.Linhas(n.Ny, n.Nx, (j0, j1) =>
            {
                for (int j = j0; j < j1; j++)
                    for (int i = 0; i < n.Nx; i++) { int k = n.I(i, j); _q[k] = Aplicar(n, _d, k); }
            });
            double dq = Produto(_d, _q);
            if (!(dq > 0) || !(rz > 0)) break;
            double a = rz / dq;
            Combinar(a, _d, 1, P);
            Combinar(-a, _q, 1, _r);
            UltimasIteracoes = it;
            if (Maximo(_r) <= tolerancia) break;
            PreCondicionar();
            LimparBordas(n, z);
            double novo = Produto(_r, z), beta = novo / rz;
            rz = novo;
            Combinar(1, z, beta, _d);
        }
        LimparBordas(n, P);
        Fantasmas(n, P);
    }

    /// <summary>Zera as células fantasmas laterais, que o modo periódico usa como rascunho.</summary>
    private void LimparBordas(Nivel n, double[] x)
    {
        if (!_periodicoX) return;
        for (int j = 0; j < n.Ny; j++) { x[n.I(-1, j)] = 0; x[n.I(n.Nx, j)] = 0; }
    }
}
