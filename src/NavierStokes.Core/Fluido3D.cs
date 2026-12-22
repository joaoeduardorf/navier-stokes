namespace NavierStokes.Core;

/// <summary>
/// Navier-Stokes incompressível 3D num cubo periódico de lado 2π, por método pseudoespectral:
/// RK4 com fator integrante (a viscosidade é resolvida exatamente) e corte de 2/3 contra aliasing.
/// </summary>
public sealed class Fluido3D
{
    public readonly int N, KMax;
    public readonly double Viscosidade;
    private readonly int _n3;
    private readonly Fft3D _fft;
    private readonly int[] _k;
    // Velocidade no espaço de Fourier: [componente] → parte real / imaginária
    private readonly double[][] _ur = Novo(), _ui = Novo(), _ar = Novo(), _ai = Novo(),
                                _nr = Novo(), _ni = Novo(), _sr = Novo(), _si = Novo();
    // Pares empacotados no espaço físico: (u, v), (w, ωx), (ωy, ωz)
    private readonly double[][] _fr = Novo(), _fi = Novo();

    /// <summary>|ω| no espaço físico, no início do último passo.</summary>
    public readonly float[] ModuloVorticidade;
    public double[] Espectro { get; private set; }
    public double Tempo { get; private set; }
    public double Energia { get; private set; }
    public double Enstrofia { get; private set; }
    public double VorticidadeMaxima { get; private set; }
    private double _velMax = 1;

    private static double[][] Novo() => new double[3][];

    public Fluido3D(int n, double viscosidade)
    {
        N = n; Viscosidade = viscosidade; _n3 = n * n * n;
        KMax = (n - 1) / 3;
        _fft = new Fft3D(n);
        _k = new int[n];
        for (int i = 0; i < n; i++) _k[i] = i <= n / 2 ? i : i - n;
        foreach (var grupo in new[] { _ur, _ui, _ar, _ai, _nr, _ni, _sr, _si, _fr, _fi })
            for (int c = 0; c < 3; c++) grupo[c] = new double[_n3];
        ModuloVorticidade = new float[_n3];
        Espectro = new double[KMax + 1];
    }

    /// <summary>Vórtice de Taylor-Green: começa liso e simples, e a dinâmica cria escalas cada vez menores.</summary>
    public static Fluido3D TaylorGreen(int n, double viscosidade)
    {
        var f = new Fluido3D(n, viscosidade);
        f.Definir((x, y, z) => (Math.Sin(x) * Math.Cos(y) * Math.Cos(z), -Math.Cos(x) * Math.Sin(y) * Math.Cos(z), 0));
        return f;
    }

    public void Definir(Func<double, double, double, (double, double, double)> vel)
    {
        double h = 2 * Math.PI / N;
        for (int z = 0, q = 0; z < N; z++)
            for (int y = 0; y < N; y++)
                for (int x = 0; x < N; x++, q++)
                    (_ur[0][q], _ur[1][q], _ur[2][q]) = vel(x * h, y * h, z * h);
        for (int c = 0; c < 3; c++) { Array.Clear(_ui[c]); _fft.Transformar(_ur[c], _ui[c], false); }
        NaoLinear(_ur, _ui, true);
        Medir();
    }

    /// <summary>
    /// Começa com filamentos de vórtice de espessura gaussiana ao longo das curvas dadas. Cada curva percorre s de 0 a 1 e
    /// deve fechar em si mesma ou na cópia periódica do cubo.
    /// </summary>
    /// <param name="circulacao">Circulação Γ de cada filamento, no sentido em que s cresce.</param>
    /// <param name="nucleo">Desvio-padrão da espessura.</param>
    public void DefinirFilamentos(double circulacao, double nucleo, params Func<double, (double X, double Y, double Z)>[] curvas)
    {
        double h = 2 * Math.PI / N, alcance = 5.5 * nucleo, norma = circulacao / Math.Pow(2 * Math.PI * nucleo * nucleo, 1.5);
        for (int c = 0; c < 3; c++) { Array.Clear(_ur[c]); Array.Clear(_ui[c]); }

        // Vorticidade: soma de gaussianas em pontos bem mais próximos entre si do que a espessura.
        const int Pontos = 600;
        var trechos = new List<(double X, double Y, double Z, double Dx, double Dy, double Dz)>();
        foreach (var curva in curvas)
            for (int p = 0; p < Pontos; p++)
            {
                var (x0, y0, z0) = curva((double)p / Pontos);
                var (x1, y1, z1) = curva((p + 1.0) / Pontos);
                trechos.Add(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2, x1 - x0, y1 - y0, z1 - z0));
            }
        Parallel.For(0, N, k =>
        {
            foreach (var t in trechos)
            {
                double dz = Math.IEEERemainder(k * h - t.Z, 2 * Math.PI);
                if (Math.Abs(dz) > alcance) continue;
                for (int j = 0; j < N; j++)
                {
                    double dy = Math.IEEERemainder(j * h - t.Y, 2 * Math.PI), d2 = dz * dz + dy * dy;
                    if (d2 > alcance * alcance) continue;
                    int i0 = (int)Math.Ceiling((t.X - alcance) / h), i1 = (int)Math.Floor((t.X + alcance) / h);
                    for (int i = i0; i <= i1; i++)
                    {
                        double dx = i * h - t.X, g = norma * Math.Exp(-(d2 + dx * dx) / (2 * nucleo * nucleo));
                        int q = (k * N + j) * N + (i & (N - 1));
                        _ur[0][q] += g * t.Dx; _ur[1][q] += g * t.Dy; _ur[2][q] += g * t.Dz;
                    }
                }
            }
        });
        for (int c = 0; c < 3; c++) _fft.Transformar(_ur[c], _ui[c], false);

        // Velocidade cujo rotacional é essa vorticidade: û = i k × ω̂ / k². Sai sem divergência por construção.
        PorModo((q, kx, ky, kz) =>
        {
            double k2 = kx * kx + ky * ky + kz * kz;
            if (k2 == 0 || Math.Abs(kx) > KMax || Math.Abs(ky) > KMax || Math.Abs(kz) > KMax)
            {
                for (int c = 0; c < 3; c++) _ur[c][q] = _ui[c][q] = 0;
                return;
            }
            double ar = _ur[0][q], ai = _ui[0][q], br = _ur[1][q], bi = _ui[1][q], cr = _ur[2][q], ci = _ui[2][q];
            _ur[0][q] = -(ky * ci - kz * bi) / k2; _ui[0][q] = (ky * cr - kz * br) / k2;
            _ur[1][q] = -(kz * ai - kx * ci) / k2; _ui[1][q] = (kz * ar - kx * cr) / k2;
            _ur[2][q] = -(kx * bi - ky * ai) / k2; _ui[2][q] = (kx * br - ky * ar) / k2;
        });
        NaoLinear(_ur, _ui, true);
        Medir();
    }

    private void PorModo(Action<int, int, int, int> corpo) => Parallel.For(0, N, z =>
    {
        int q = z * N * N;
        for (int y = 0; y < N; y++)
            for (int x = 0; x < N; x++, q++) corpo(q, _k[x], _k[y], _k[z]);
    });

    /// <summary>_n = projeção sem divergência de (u × ω), que é −(u·∇)u a menos de um gradiente (absorvido pela pressão).</summary>
    private void NaoLinear(double[][] ur, double[][] ui, bool medir)
    {
        PorModo((q, kx, ky, kz) =>
        {
            double ar = ur[0][q], ai = ui[0][q], br = ur[1][q], bi = ui[1][q], cr = ur[2][q], ci = ui[2][q];
            // ω = i k × u
            double oxr = -(ky * ci - kz * bi), oxi = ky * cr - kz * br;
            double oyr = -(kz * ai - kx * ci), oyi = kz * ar - kx * cr;
            double ozr = -(kx * bi - ky * ai), ozi = kx * br - ky * ar;
            // Dois campos reais por transformada: F + iG
            _fr[0][q] = ar - bi; _fi[0][q] = ai + br;
            _fr[1][q] = cr - oxi; _fi[1][q] = ci + oxr;
            _fr[2][q] = oyr - ozi; _fi[2][q] = oyi + ozr;
        });
        for (int c = 0; c < 3; c++) _fft.Transformar(_fr[c], _fi[c], true);

        var trava = new object();
        double wMax = 0, vMax = 0;
        Parallel.For(0, N, () => (0.0, 0.0), (z, _, m) =>
        {
            for (int q = z * N * N; q < (z + 1) * N * N; q++)
            {
                double u = _fr[0][q], v = _fi[0][q], w = _fr[1][q], ox = _fi[1][q], oy = _fr[2][q], oz = _fi[2][q];
                if (medir)
                {
                    double o = ox * ox + oy * oy + oz * oz;
                    ModuloVorticidade[q] = (float)Math.Sqrt(o);
                    m = (Math.Max(m.Item1, o), Math.Max(m.Item2, Math.Abs(u) + Math.Abs(v) + Math.Abs(w)));
                }
                _fr[0][q] = v * oz - w * oy; _fi[0][q] = w * ox - u * oz;
                _fr[1][q] = u * oy - v * ox; _fi[1][q] = 0;
            }
            return m;
        }, m => { lock (trava) { wMax = Math.Max(wMax, m.Item1); vMax = Math.Max(vMax, m.Item2); } });
        if (medir) { VorticidadeMaxima = Math.Sqrt(wMax); _velMax = vMax; }

        _fft.Transformar(_fr[0], _fi[0], false);
        _fft.Transformar(_fr[1], _fi[1], false);

        PorModo((q, kx, ky, kz) =>
        {
            int k2 = kx * kx + ky * ky + kz * kz;
            if (k2 == 0 || Math.Abs(kx) > KMax || Math.Abs(ky) > KMax || Math.Abs(kz) > KMax)
            {
                for (int c = 0; c < 3; c++) _nr[c][q] = _ni[c][q] = 0;
                return;
            }
            // Separa os dois campos reais usando a simetria F(−k) = F(k)*
            int m = ((N - kz) % N * N + (N - ky) % N) * N + (N - kx) % N;
            double hr = _fr[0][q], hi = _fi[0][q], gr = _fr[0][m], gi = _fi[0][m];
            double ar = 0.5 * (hr + gr), ai = 0.5 * (hi - gi), br = 0.5 * (hi + gi), bi = -0.5 * (hr - gr);
            double cr = _fr[1][q], ci = _fi[1][q];
            double dr = (kx * ar + ky * br + kz * cr) / k2, di = (kx * ai + ky * bi + kz * ci) / k2;
            _nr[0][q] = ar - kx * dr; _ni[0][q] = ai - kx * di;
            _nr[1][q] = br - ky * dr; _ni[1][q] = bi - ky * di;
            _nr[2][q] = cr - kz * dr; _ni[2][q] = ci - kz * di;
        });
    }

    public void Passo(double dtMax = double.PositiveInfinity)
    {
        NaoLinear(_ur, _ui, true);
        double dt = Math.Min(Math.Min(2 * Math.PI / N / Math.Max(_velMax, 1e-9), 0.05), dtMax);
        double nu = Viscosidade;
        // e = exp(−νk²dt/2): decaimento viscoso exato em meio passo
        Estagio((e, u, n) => (e * (u + dt / 2 * n), e * e * (u + dt / 6 * n), false), dt, nu);
        NaoLinear(_ar, _ai, false);
        Estagio((e, u, n) => (e * u + dt / 2 * n, dt / 3 * e * n, true), dt, nu);
        NaoLinear(_ar, _ai, false);
        Estagio((e, u, n) => (e * e * u + dt * e * n, dt / 3 * e * n, true), dt, nu);
        NaoLinear(_ar, _ai, false);
        Estagio((_, _, n) => (0, dt / 6 * n, true), dt, nu);
        for (int c = 0; c < 3; c++)
        {
            Array.Copy(_sr[c], _ur[c], _n3); Array.Copy(_si[c], _ui[c], _n3);
        }
        Tempo += dt;
        Medir();
    }

    /// <summary>Aplica a mesma fórmula a todas as componentes: devolve o próximo estágio e a parcela da soma final.</summary>
    private void Estagio(Func<double, double, double, (double Prox, double Parcela, bool Acumula)> f, double dt, double nu)
    {
        var exp = new double[3 * (N / 2) * (N / 2) + 1];
        for (int i = 0; i < exp.Length; i++) exp[i] = Math.Exp(-nu * i * dt / 2);
        PorModo((q, kx, ky, kz) =>
        {
            if (Math.Abs(kx) > KMax || Math.Abs(ky) > KMax || Math.Abs(kz) > KMax) return;
            double e = exp[kx * kx + ky * ky + kz * kz];
            for (int c = 0; c < 3; c++)
            {
                var (p, s, ac) = f(e, _ur[c][q], _nr[c][q]);
                _ar[c][q] = p; _sr[c][q] = ac ? _sr[c][q] + s : s;
                (p, s, ac) = f(e, _ui[c][q], _ni[c][q]);
                _ai[c][q] = p; _si[c][q] = ac ? _si[c][q] + s : s;
            }
        });
    }

    private void Medir()
    {
        var espectro = new double[KMax + 1];
        double en = 0, z2 = 0;
        for (int z = 0, q = 0; z < N; z++)
            for (int y = 0; y < N; y++)
                for (int x = 0; x < N; x++, q++)
                {
                    double e = 0;
                    for (int c = 0; c < 3; c++) e += _ur[c][q] * _ur[c][q] + _ui[c][q] * _ui[c][q];
                    if (e == 0) continue;
                    e *= 0.5;
                    double k2 = _k[x] * _k[x] + _k[y] * _k[y] + _k[z] * _k[z];
                    en += e; z2 += k2 * e;
                    int casca = (int)Math.Round(Math.Sqrt(k2));
                    if (casca <= KMax) espectro[casca] += e;
                }
        Energia = en; Enstrofia = z2; Espectro = espectro;
    }

    /// <summary>
    /// A malha ainda enxerga as menores estruturas? Exige energia desprezível na menor escala representada.
    /// Com o limite 1e-4, a vorticidade máxima fica a cerca de 2% da obtida com o dobro da malha.
    /// Quando deixa de valer, os números passam a ser artefato da malha, não da equação.
    /// </summary>
    public bool Resolvido => Math.Max(Espectro[KMax], Espectro[KMax - 1]) < 1e-4 * Espectro.Max();
}
