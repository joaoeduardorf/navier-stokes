using System.Globalization;
using System.Windows;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace NavierStokes.App;

/// <summary>Mostra o campo 2D e traduz o mouse para coordenadas do domínio.</summary>
public sealed class TelaCampo : FrameworkElement
{
    private WriteableBitmap? _img, _tracos, _solidos;
    private Quadro? _q;
    private Point? _cursor; // em coordenadas do domínio
    private double _raio = 0.03;

    /// <summary>Posição no domínio (y para cima) e botões.</summary>
    public event Action<Point, MouseEventArgs>? Movimento;
    public event Action<Point, MouseButtonEventArgs>? Pressionado;
    public event Action? Solto, Saiu, RaioMudou;

    /// <summary>Etiqueta no canto da imagem; vazia não aparece.</summary>
    public string Etiqueta { get; set; } = "";
    public Brush CorEtiqueta { get; set; } = Brushes.Black;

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
        if (q.Tracos is { } t) Copiar(t, ref _tracos);
        if (q.Solidos is { } o && !ReferenceEquals(o, _q?.Solidos)) Copiar(o, ref _solidos);
        _q = q;
        InvalidateVisual();
    }

    private static void Copiar(Camada c, ref WriteableBitmap? img)
    {
        if (img is null || img.PixelWidth != c.Largura || img.PixelHeight != c.Altura)
            img = new WriteableBitmap(c.Largura, c.Altura, 96, 96, PixelFormats.Pbgra32, null);
        img.WritePixels(new Int32Rect(0, 0, c.Largura, c.Altura), c.Pixels, c.Largura * 4, 0);
    }

    /// <summary>Marca o pincel neste ponto do domínio, mesmo que o mouse esteja sobre a outra tela.</summary>
    public void Apontar(Point? p) { _cursor = p; InvalidateVisual(); }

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
        return new Point((p.X - a.X) / a.Width * _q!.Largura, (a.Bottom - p.Y) / a.Height * _q.Altura);
    }

    protected override void OnMouseMove(MouseEventArgs e) { if (Dominio(e) is { } p) Movimento?.Invoke(p, e); }
    protected override void OnMouseDown(MouseButtonEventArgs e) { CaptureMouse(); if (Dominio(e) is { } p) Pressionado?.Invoke(p, e); }
    protected override void OnMouseUp(MouseButtonEventArgs e) { ReleaseMouseCapture(); Solto?.Invoke(); }
    protected override void OnMouseLeave(MouseEventArgs e) => Saiu?.Invoke();
    protected override void OnMouseWheel(MouseWheelEventArgs e) { RaioPincel *= e.Delta > 0 ? 1.15 : 1 / 1.15; RaioMudou?.Invoke(); }

    protected override void OnRender(DrawingContext dc)
    {
        dc.DrawRectangle(Brushes.Transparent, null, new Rect(RenderSize));
        if (_q is null || _img is null) return;
        var a = Area();
        if (a.IsEmpty) return;
        double s = a.Width / _q.Largura;
        dc.PushClip(new RectangleGeometry(a, 6, 6));
        dc.DrawImage(_img, a);
        if (_q.Solidos is not null) dc.DrawImage(_solidos, a);
        if (_q.Tracos is not null) dc.DrawImage(_tracos, a);
        if (_cursor is { } p)
        {
            var c = new Point(a.X + p.X * s, a.Bottom - p.Y * s);
            dc.DrawEllipse(null, new Pen(Brushes.Black, 2.5), c, _raio * s, _raio * s);
            dc.DrawEllipse(null, new Pen(Brushes.White, 1.2), c, _raio * s, _raio * s);
        }
        dc.Pop();
        if (Etiqueta == "") return;
        var texto = new FormattedText(Etiqueta, CultureInfo.CurrentCulture, FlowDirection.LeftToRight,
            new Typeface(new FontFamily("Segoe UI"), FontStyles.Normal, FontWeights.SemiBold, FontStretches.Normal), 12, Brushes.White, VisualTreeHelper.GetDpi(this).PixelsPerDip);
        dc.DrawRoundedRectangle(CorEtiqueta, null, new Rect(a.X + 8, a.Y + 8, texto.Width + 16, texto.Height + 6), 4, 4);
        dc.DrawText(texto, new Point(a.X + 16, a.Y + 11));
    }
}
