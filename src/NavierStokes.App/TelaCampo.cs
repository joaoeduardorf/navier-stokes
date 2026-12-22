using System.Windows;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace NavierStokes.App;

/// <summary>Mostra o campo 2D e traduz o mouse para coordenadas do domínio.</summary>
public sealed class TelaCampo : FrameworkElement
{
    private WriteableBitmap? _img;
    private Quadro? _q;
    private Point? _cursor;
    private double _raio = 0.03;

    /// <summary>Posição no domínio (y para cima) e botões.</summary>
    public event Action<Point, MouseEventArgs>? Movimento;
    public event Action<Point, MouseButtonEventArgs>? Pressionado;
    public event Action? Solto, Saiu;

    public double RaioPincel { get => _raio; set { _raio = Math.Clamp(value, 0.01, 0.15); InvalidateVisual(); } }

    public TelaCampo()
    {
        ClipToBounds = true; Cursor = Cursors.Cross;
        RenderOptions.SetBitmapScalingMode(this, BitmapScalingMode.HighQuality);
    }

    public void Mostrar(Quadro q)
    {
        if (_img is null || _img.PixelWidth != q.Nx || _img.PixelHeight != q.Ny)
            _img = new WriteableBitmap(q.Nx, q.Ny, 96, 96, PixelFormats.Bgr32, null);
        _img.WritePixels(new Int32Rect(0, 0, q.Nx, q.Ny), q.Pixels, q.Nx * 4, 0);
        _q = q;
        InvalidateVisual();
    }

    private Rect Area()
    {
        if (_q is null || ActualWidth <= 0) return Rect.Empty;
        double s = Math.Min(ActualWidth / _q.Largura, ActualHeight / _q.Altura);
        double w = _q.Largura * s, h = _q.Altura * s;
        return new Rect((ActualWidth - w) / 2, (ActualHeight - h) / 2, w, h);
    }

    private Point? Dominio(MouseEventArgs e)
    {
        var a = Area();
        if (a.IsEmpty) return null;
        var p = e.GetPosition(this);
        _cursor = p;
        return new Point((p.X - a.X) / a.Width * _q!.Largura, (a.Bottom - p.Y) / a.Height * _q.Altura);
    }

    protected override void OnMouseMove(MouseEventArgs e) { if (Dominio(e) is { } p) Movimento?.Invoke(p, e); }
    protected override void OnMouseDown(MouseButtonEventArgs e) { CaptureMouse(); if (Dominio(e) is { } p) Pressionado?.Invoke(p, e); }
    protected override void OnMouseUp(MouseButtonEventArgs e) { ReleaseMouseCapture(); Solto?.Invoke(); }
    protected override void OnMouseLeave(MouseEventArgs e) { _cursor = null; Saiu?.Invoke(); }
    protected override void OnMouseWheel(MouseWheelEventArgs e) => RaioPincel *= e.Delta > 0 ? 1.15 : 1 / 1.15;

    private static readonly Brush Traco = Congelar(new SolidColorBrush(Color.FromArgb(150, 255, 255, 255)));
    private static readonly Brush TracoEscuro = Congelar(new SolidColorBrush(Color.FromArgb(130, 20, 30, 45)));
    private static Brush Congelar(Brush b) { b.Freeze(); return b; }

    protected override void OnRender(DrawingContext dc)
    {
        dc.DrawRectangle(Brushes.Transparent, null, new Rect(RenderSize));
        if (_q is null || _img is null) return;
        var a = Area();
        if (a.IsEmpty) return;
        double s = a.Width / _q.Largura;
        dc.PushClip(new RectangleGeometry(a, 6, 6));
        dc.DrawImage(_img, a);
        if (!_q.Tracos.IsEmpty())
        {
            // Traços claros sobre campos escuros; escuros sobre a paleta divergente, cujo zero é claro.
            var pen = new Pen(_q.Minimo < 0 ? TracoEscuro : Traco, 1.1 / s);
            pen.Freeze();
            dc.PushTransform(new MatrixTransform(s, 0, 0, s, a.X, a.Y));
            dc.DrawGeometry(null, pen, _q.Tracos);
            dc.Pop();
        }
        if (_cursor is { } c)
        {
            dc.DrawEllipse(null, new Pen(Brushes.Black, 2.5), c, _raio * s, _raio * s);
            dc.DrawEllipse(null, new Pen(Brushes.White, 1.2), c, _raio * s, _raio * s);
        }
        dc.Pop();
    }
}
