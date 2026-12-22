using System.Windows;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace NavierStokes.App;

/// <summary>Desenha |ω| em 3D: um raio por pixel atravessa o cubo, acumulando brilho e opacidade.</summary>
public sealed class Volume : FrameworkElement
{
    private const int L = 440;
    private readonly WriteableBitmap _img = new(L, L, 96, 96, PixelFormats.Bgr32, null);
    private readonly int[] _px = new int[L * L];
    private float[]? _campo;
    private int _n;
    private double _teto = 1, _giro = 0.65, _inclina = 0.42;
    private Point _ant;

    public Volume() { Cursor = Cursors.SizeAll; RenderOptions.SetBitmapScalingMode(this, BitmapScalingMode.HighQuality); }

    public void Mostrar(float[] campo, int n, double teto) { _campo = campo; _n = n; _teto = Math.Max(teto, 1e-6); Tracar(); }

    protected override void OnMouseDown(MouseButtonEventArgs e) { CaptureMouse(); _ant = e.GetPosition(this); }
    protected override void OnMouseUp(MouseButtonEventArgs e) => ReleaseMouseCapture();
    protected override void OnMouseMove(MouseEventArgs e)
    {
        if (e.LeftButton != MouseButtonState.Pressed) return;
        var p = e.GetPosition(this);
        _giro -= (p.X - _ant.X) * 0.008;
        _inclina = Math.Clamp(_inclina + (p.Y - _ant.Y) * 0.008, -1.5, 1.5);
        _ant = p;
        Tracar();
    }

    private void Tracar()
    {
        if (_campo is not { } c) return;
        int n = _n;
        double cg = Math.Cos(_giro), sg = Math.Sin(_giro), ci = Math.Cos(_inclina), si = Math.Sin(_inclina);
        // Base da câmera (projeção ortográfica): direção do olhar, direita e cima
        double dx = -sg * ci, dy = -cg * ci, dz = -si, rx = -cg, ry = sg, ux = -sg * si, uy = -cg * si, uz = ci;
        double passo = 1.0 / n;
        var pal = Paleta.Fogo.Tabela;
        Parallel.For(0, L, j =>
        {
            for (int i = 0; i < L; i++)
            {
                double a = (i + 0.5) / L * 1.76 - 0.88, b = 0.88 - (j + 0.5) / L * 1.76;
                double ox = 0.5 + a * rx + b * ux, oy = 0.5 + a * ry + b * uy, oz = 0.5 + b * uz;
                double t0 = -2, t1 = 2;
                Fatia(ox, dx, ref t0, ref t1); Fatia(oy, dy, ref t0, ref t1); Fatia(oz, dz, ref t0, ref t1);
                double R = 11, G = 18, B = 29;
                if (t1 > t0)
                {
                    double tr = 0, tg = 0, tb = 0, luz = 1;
                    for (double t = t0 + passo / 2; t < t1 && luz > 0.02; t += passo)
                    {
                        double v = Amostra(c, n, (ox + t * dx) * n, (oy + t * dy) * n, (oz + t * dz) * n) / _teto;
                        if (v < 0.22) continue;
                        double s = Math.Min((v - 0.22) / 0.78, 1), op = 1 - Math.Exp(-(0.4 + 14 * s * s) * passo * 2.5);
                        int cor = pal[(int)((0.25 + 0.75 * s) * 255)];
                        tr += luz * op * (cor >> 16 & 255); tg += luz * op * (cor >> 8 & 255); tb += luz * op * (cor & 255);
                        luz *= 1 - op;
                    }
                    R = tr + luz * 19; G = tg + luz * 29; B = tb + luz * 43;
                }
                _px[j * L + i] = Paleta.Empacotar((int)Math.Min(R, 255), (int)Math.Min(G, 255), (int)Math.Min(B, 255));
            }
        });
        _img.WritePixels(new Int32Rect(0, 0, L, L), _px, L * 4, 0);
        InvalidateVisual();
    }

    private static void Fatia(double o, double d, ref double t0, ref double t1)
    {
        if (Math.Abs(d) < 1e-9) { if (o < 0 || o > 1) t1 = t0 - 1; return; }
        double a = -o / d, b = (1 - o) / d;
        t0 = Math.Max(t0, Math.Min(a, b)); t1 = Math.Min(t1, Math.Max(a, b));
    }

    private static double Amostra(float[] c, int n, double x, double y, double z)
    {
        int m = n - 1, i = (int)x, j = (int)y, k = (int)z;
        double fx = x - i, fy = y - j, fz = z - k;
        int i1 = (i + 1) & m, j0 = (j & m) * n, j1 = ((j + 1) & m) * n, k0 = (k & m) * n * n, k1 = ((k + 1) & m) * n * n;
        i &= m;
        double a = (1 - fy) * ((1 - fx) * c[k0 + j0 + i] + fx * c[k0 + j0 + i1]) + fy * ((1 - fx) * c[k0 + j1 + i] + fx * c[k0 + j1 + i1]);
        double b = (1 - fy) * ((1 - fx) * c[k1 + j0 + i] + fx * c[k1 + j0 + i1]) + fy * ((1 - fx) * c[k1 + j1 + i] + fx * c[k1 + j1 + i1]);
        return (1 - fz) * a + fz * b;
    }

    protected override void OnRender(DrawingContext dc)
    {
        double s = Math.Min(ActualWidth, ActualHeight);
        dc.PushClip(new RectangleGeometry(new Rect(RenderSize), 6, 6));
        dc.DrawRectangle(new SolidColorBrush(Color.FromRgb(11, 18, 29)), null, new Rect(RenderSize));
        dc.DrawImage(_img, new Rect((ActualWidth - s) / 2, (ActualHeight - s) / 2, s, s));
        dc.Pop();
    }
}
