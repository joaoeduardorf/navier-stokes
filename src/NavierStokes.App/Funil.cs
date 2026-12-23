using System.Windows;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using NavierStokes.Core;

namespace NavierStokes.App;

/// <summary>Tornado em 3D: a nuvem aparece onde a pressão cai bastante, e os detritos acompanham o vento.</summary>
public sealed class Funil : FrameworkElement
{
    private const int L = 460, Detritos = 2600;
    private const double Janela = 1.24; // largura do que aparece, em alturas do cilindro
    private readonly WriteableBitmap _img = new(L, L, 96, 96, PixelFormats.Bgr32, null);
    private readonly int[] _px = new int[L * L];
    private readonly double[] _x = new double[Detritos], _y = new double[Detritos], _z = new double[Detritos];
    private readonly Random _sorte = new(7);
    private RetratoTornado? _q;
    private double _giro, _inclina = 0.2, _passo;
    private Point _ant;

    public Funil()
    {
        Cursor = Cursors.SizeAll;
        RenderOptions.SetBitmapScalingMode(this, BitmapScalingMode.HighQuality);
        Reiniciar();
    }

    public void Reiniciar() { _q = null; for (int n = 0; n < Detritos; n++) Semear(n, _sorte.NextDouble() * 0.3); }

    private void Semear(int n, double z)
    {
        double a = _sorte.NextDouble() * 2 * Math.PI, r = 0.75 * Math.Sqrt(_sorte.NextDouble());
        _x[n] = r * Math.Cos(a); _y[n] = r * Math.Sin(a); _z[n] = 0.004 + z * z;
    }

    public void Mostrar(RetratoTornado q)
    {
        _passo = _q is null ? 0 : Math.Clamp(q.Tempo - _q.Tempo, 0, 0.2);
        _q = q;
        Tracar();
    }

    protected override void OnMouseDown(MouseButtonEventArgs e) { CaptureMouse(); _ant = e.GetPosition(this); }
    protected override void OnMouseUp(MouseButtonEventArgs e) => ReleaseMouseCapture();
    protected override void OnMouseMove(MouseEventArgs e)
    {
        if (e.LeftButton != MouseButtonState.Pressed) return;
        var p = e.GetPosition(this);
        _giro -= (p.X - _ant.X) * 0.008;
        _inclina = Math.Clamp(_inclina + (p.Y - _ant.Y) * 0.008, 0.02, 1.4);
        _ant = p; _passo = 0;
        Tracar();
    }

    /// <summary>
    /// Quanto a queda de pressão passa do necessário para condensar a umidade. Perto da base da nuvem basta pouco;
    /// junto ao chão, é preciso muito mais. É por isso que o funil desce à medida que o vórtice se intensifica.
    /// </summary>
    private static double Nuvem(RetratoTornado q, double r, double z) => q.Amostra(q.Queda, r, z) - 0.16 - 0.75 * Math.Max(0, 0.65 - z);

    private void Tracar()
    {
        if (_q is not { } q) return;
        double cg = Math.Cos(_giro), sg = Math.Sin(_giro), ci = Math.Cos(_inclina), si = Math.Sin(_inclina);
        double dx = -sg * ci, dy = -cg * ci, dz = -si, rx = -cg, ry = sg, ux = -sg * si, uy = -cg * si, uz = ci;
        const double RaioMax = 0.6, Topo = 0.97;
        Parallel.For(0, L, j =>
        {
            double b = Janela * (0.5 - (j + 0.5) / L);
            for (int i = 0; i < L; i++)
            {
                double a = Janela * ((i + 0.5) / L - 0.5);
                double ox = a * rx + b * ux, oy = a * ry + b * uy, oz = 0.5 + b * uz;
                // Fundo: céu de tempestade e chão com anéis de distância.
                double ceu = Math.Clamp(oz, 0, 1), R = 58 - 26 * ceu, G = 68 - 28 * ceu, B = 78 - 28 * ceu, fim = 3;
                double tc = -oz / dz;
                double gx = ox + tc * dx, gy = oy + tc * dy, gr = Math.Sqrt(gx * gx + gy * gy);
                if (gr < 2) // o chão some no horizonte
                {
                    double nevoa = Math.Clamp(gr / 2, 0, 1), sen = (gx * rx + gy * ry) / Math.Max(gr, 1e-6);
                    // Largura do anel: pouco mais de um pixel, visto de lado ou de frente.
                    double largura = 1.3 * Janela / L * Math.Sqrt(sen * sen + (1 - sen * sen) / (si * si));
                    double anel = gr < 0.1 ? 0 : 16 * Math.Max(0, 1 - Math.Abs(gr - 0.2 * Math.Round(gr / 0.2)) / largura) * Math.Min(1, 0.03 / largura);
                    R += (72 + anel - R) * (1 - nevoa); G += (66 + anel - G) * (1 - nevoa); B += (54 + anel - B) * (1 - nevoa);
                    fim = tc;
                }
                // Trecho do raio dentro do cilindro que contém o funil
                double A = dx * dx + dy * dy, bq = ox * dx + oy * dy, disc = bq * bq - A * (ox * ox + oy * oy - RaioMax * RaioMax);
                if (disc > 0)
                {
                    double raiz = Math.Sqrt(disc), t0 = (-bq - raiz) / A, t1 = Math.Min((-bq + raiz) / A, fim);
                    t0 = Math.Max(t0, (Topo - oz) / dz);
                    double passo = 0.011, luz = 1, soma = 0;
                    for (double t = t0 + passo * 0.5; t < t1 && luz > 0.02; t += passo)
                    {
                        double x = ox + t * dx, y = oy + t * dy, z = oz + t * dz, r = Math.Sqrt(x * x + y * y);
                        double n = Nuvem(q, r, z);
                        if (n <= 0) continue;
                        double op = 1 - Math.Exp(-Math.Min(n * 5, 1) * 38 * passo * Math.Clamp((Topo - z) / 0.12, 0, 1) * Math.Clamp((RaioMax - r) / 0.1, 0, 1));
                        // Luz vinda da esquerda e de cima; a normal aponta para fora do eixo.
                        double lado = r > 1e-6 ? (x * rx + y * ry) / r : 0;
                        soma += luz * op * (0.62 - 0.3 * lado + 0.12 * z);
                        luz *= 1 - op;
                    }
                    R = R * luz + soma * 208; G = G * luz + soma * 214; B = B * luz + soma * 220;
                }
                _px[j * L + i] = Paleta.Empacotar((int)Math.Clamp(R, 0, 255), (int)Math.Clamp(G, 0, 255), (int)Math.Clamp(B, 0, 255));
            }
        });

        for (int n = 0; n < Detritos; n++)
        {
            double x = _x[n], y = _y[n], z = _z[n], r = Math.Sqrt(x * x + y * y) + 1e-9;
            double u = q.Amostra(q.Radial, r, z), v = q.Amostra(q.Giro, r, z), w = q.Amostra(q.Vertical, r, z);
            if (z < q.H) { u *= 2 * z / q.H; v *= 2 * z / q.H; w *= z / q.H; }
            // Gira pelo ângulo exato, para os detritos rápidos não escaparem do vórtice.
            double ang = v / r * _passo, r2 = Math.Max(r + u * _passo, 1e-4), c = Math.Cos(ang), s = Math.Sin(ang);
            double nx = (x * c - y * s) / r * r2, ny = (x * s + y * c) / r * r2, nz = z + w * _passo;
            _x[n] = nx; _y[n] = ny; _z[n] = Math.Max(nz, 0.003);
            if (nz > 0.93 || r2 > 0.95) { Semear(n, 0.1 * _sorte.NextDouble()); continue; }

            double forca = Math.Min(Math.Sqrt(u * u + v * v + w * w), 1.2) / 1.2;
            double lateral = nx * rx + ny * ry, fundo = nx * dx + ny * dy;
            // Atrás do funil o detrito fica escondido.
            if (fundo > 0 && Math.Abs(lateral) < 0.5 && Nuvem(q, Math.Abs(lateral), nz) > 0.05) continue;
            double px = (lateral / Janela + 0.5) * L, py = (0.5 - (nx * ux + ny * uy + (nz - 0.5) * uz) / Janela) * L;
            int ix = (int)Math.Floor(px), iy = (int)Math.Floor(py), cor = Paleta.Fogo.Cor(0.45 + 0.5 * forca);
            // Reparte o ponto pelos quatro pixels vizinhos, para ele andar sem pular.
            double alfa = Math.Min(1, 0.4 + 1.1 * forca), fx = px - ix, fy = py - iy;
            Ponto(ix, iy, cor, alfa * (1 - fx) * (1 - fy)); Ponto(ix + 1, iy, cor, alfa * fx * (1 - fy));
            Ponto(ix, iy + 1, cor, alfa * (1 - fx) * fy); Ponto(ix + 1, iy + 1, cor, alfa * fx * fy);
        }
        _img.WritePixels(new Int32Rect(0, 0, L, L), _px, L * 4, 0);
        InvalidateVisual();

        void Ponto(int i, int j, int cor, double alfa)
        {
            if (i < 0 || j < 0 || i >= L || j >= L) return;
            int f = _px[j * L + i];
            int M(int d) => (int)((f >> d & 255) * (1 - alfa) + (cor >> d & 255) * alfa);
            _px[j * L + i] = Paleta.Empacotar(M(16), M(8), M(0));
        }
    }

    protected override void OnRender(DrawingContext dc)
    {
        double s = Math.Max(ActualWidth, ActualHeight);
        // Preenche a área toda, cortando as laterais; o funil fica sempre no centro.
        dc.PushClip(new RectangleGeometry(new Rect(RenderSize), 6, 6));
        dc.DrawImage(_img, new Rect((ActualWidth - s) / 2, (ActualHeight - s) / 2, s, s));
        dc.Pop();
    }
}
