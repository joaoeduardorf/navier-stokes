using System.Globalization;
using System.Windows;
using System.Windows.Media;

namespace NavierStokes.App;

public sealed class Serie(string nome, Color cor)
{
    public string Nome { get; set; } = nome;
    public Color Cor { get; set; } = cor;
    public List<Point> Pontos { get; } = [];
    /// <summary>A partir deste x os dados deixam de ser confiáveis e são desenhados tracejados.</summary>
    public double? LimiteConfiavel { get; set; }
    /// <summary>Marca cada ponto com um círculo.</summary>
    public bool Marcadores { get; set; }
}

/// <summary>Gráfico de linhas pequeno, com título, eixos e o valor atual.</summary>
public sealed class Grafico : FrameworkElement
{
    public string Titulo { get; set; } = "";
    public string? EixoX { get; set; }
    public bool LogX { get; set; }
    public bool LogY { get; set; }
    public bool Legenda { get; set; }
    public double? MinYFixo { get; set; }
    public string Formato { get; set; } = "0.00";
    public List<Serie> Series { get; } = [];

    private static readonly Brush Tinta = B(0x16232E), Suave = B(0x566573);
    private static readonly Pen Grade = P(0xE1E6E9, 1);
    private static Brush B(uint c) { var b = new SolidColorBrush(Color.FromRgb((byte)(c >> 16), (byte)(c >> 8), (byte)c)); b.Freeze(); return b; }
    private static Pen P(uint c, double w) { var p = new Pen(B(c), w); p.Freeze(); return p; }

    private FormattedText Texto(string s, double tam, Brush cor, bool forte = false) =>
        new(s, CultureInfo.CurrentCulture, FlowDirection.LeftToRight,
            new Typeface(new FontFamily("Segoe UI"), FontStyles.Normal, forte ? FontWeights.SemiBold : FontWeights.Normal, FontStretches.Normal),
            tam, cor, VisualTreeHelper.GetDpi(this).PixelsPerDip);

    protected override void OnRender(DrawingContext dc)
    {
        double w = ActualWidth, h = ActualHeight;
        if (w < 80 || h < 60) return;
        dc.DrawText(Texto(Titulo, 12, Tinta, true), new Point(0, 0));

        double topo = 22;
        if (Legenda)
        {
            double x = 0;
            foreach (var s in Series)
            {
                var t = Texto(s.Nome, 11, Suave);
                if (x > 0 && x + 18 + t.Width > w) { x = 0; topo += 16; }
                dc.DrawRectangle(new SolidColorBrush(s.Cor), null, new Rect(x, topo + 6, 12, 3));
                dc.DrawText(t, new Point(x + 16, topo));
                x += t.Width + 30;
            }
            topo += 20;
        }

        bool Vale(Point p) => (!LogX || p.X > 0) && (!LogY || p.Y > 0) && double.IsFinite(p.Y);
        double x0 = double.MaxValue, x1 = double.MinValue, y0 = double.MaxValue, y1 = double.MinValue;
        foreach (var s in Series)
            foreach (var p in s.Pontos)
            {
                if (!Vale(p)) continue;
                x0 = Math.Min(x0, p.X); x1 = Math.Max(x1, p.X); y0 = Math.Min(y0, p.Y); y1 = Math.Max(y1, p.Y);
            }
        if (x1 < x0) return;
        if (LogY) { y1 *= 1.3; y0 = Math.Max(y0 / 1.3, y1 * 1e-10); }
        else
        {
            if (MinYFixo is { } m) y0 = m;
            double folga = Math.Max((y1 - y0) * 0.08, Math.Max(Math.Abs(y1) * 0.02, 1e-6));
            y1 += folga; if (MinYFixo is null) y0 -= folga;
        }
        if (LogY && y1 <= y0) y0 = y1 / 10;
        if (x1 <= x0) x1 = x0 + 1e-3;

        double fx(double v) => LogX ? Math.Log10(v) : v;
        double fy(double v) => LogY ? Math.Log10(Math.Max(v, y0)) : v;
        double esq = 42, dir = w - 6, baixo = h - (EixoX is null ? 18 : 32);
        double X(double v) => esq + (fx(v) - fx(x0)) / (fx(x1) - fx(x0)) * (dir - esq);
        double Y(double v) => baixo - (fy(v) - fy(y0)) / (fy(y1) - fy(y0)) * (baixo - topo);

        foreach (double v in Marcas(y0, y1, LogY, 4))
        {
            double y = Math.Round(Y(v)) + 0.5;
            dc.DrawLine(Grade, new Point(esq, y), new Point(dir, y));
            var t = Texto(LogY && y1 / y0 > 100 ? Potencia(v) : Curto(v), 10.5, Suave);
            dc.DrawText(t, new Point(esq - 6 - t.Width, y - t.Height / 2));
        }
        double ultimo = double.MinValue;
        foreach (double v in Marcas(x0, x1, LogX, 5))
        {
            var t = Texto(Curto(v), 10.5, Suave);
            double x = Math.Clamp(X(v) - t.Width / 2, esq - 4, dir - t.Width);
            if (x < ultimo + 8) continue;
            dc.DrawText(t, new Point(x, baixo + 3));
            ultimo = x + t.Width;
        }
        if (EixoX is not null) { var t = Texto(EixoX, 10.5, Suave); dc.DrawText(t, new Point((esq + dir - t.Width) / 2, h - 15)); }

        foreach (var s in Series)
        {
            var cor = new SolidColorBrush(s.Cor);
            double corte = s.LimiteConfiavel ?? double.MaxValue;
            Linha(s.Pontos.Where(p => Vale(p) && p.X <= corte), new Pen(cor, 1.8) { LineJoin = PenLineJoin.Round });
            if (s.LimiteConfiavel is { } l)
            {
                Linha(s.Pontos.Where(p => Vale(p) && p.X >= l), new Pen(cor, 1.2) { DashStyle = new DashStyle([2, 2.5], 0) });
                var pt = s.Pontos.FirstOrDefault(p => p.X >= l && Vale(p));
                if (pt.X > 0) dc.DrawEllipse(Brushes.White, new Pen(cor, 1.6), new Point(X(pt.X), Y(pt.Y)), 3.5, 3.5);
            }
        }
        foreach (var s in Series.Where(s => s.Marcadores))
            foreach (var p in s.Pontos.Where(Vale)) dc.DrawEllipse(new SolidColorBrush(s.Cor), null, new Point(X(p.X), Y(p.Y)), 2.8, 2.8);
        if (!Legenda)
        {
            // Valores atuais à direita do título; com mais de uma série, cada um na cor da sua.
            double x = w - 2;
            foreach (var s in Series.AsEnumerable().Reverse().Where(s => s.Pontos.Count > 0))
            {
                string valor = s.Pontos[^1].Y.ToString(Formato);
                var t = Series.Count == 1 ? Texto(valor, 12, Tinta, true) : Texto($"{s.Nome} {valor}", 12, new SolidColorBrush(s.Cor), true);
                dc.DrawText(t, new Point(x -= t.Width, 0));
                x -= 10;
            }
        }

        void Linha(IEnumerable<Point> pts, Pen pen)
        {
            var g = new StreamGeometry();
            using (var c = g.Open())
            {
                bool primeiro = true;
                foreach (var p in pts)
                {
                    var q = new Point(X(p.X), Y(p.Y));
                    if (primeiro) c.BeginFigure(q, false, false); else c.LineTo(q, true, true);
                    primeiro = false;
                }
            }
            g.Freeze();
            dc.DrawGeometry(null, pen, g);
        }
    }

    private static IEnumerable<double> Marcas(double a, double b, bool log, int n)
    {
        if (log)
        {
            int e0 = (int)Math.Ceiling(Math.Log10(a) - 1e-9), e1 = (int)Math.Floor(Math.Log10(b) + 1e-9);
            if (b / a <= 100) // até duas décadas: marca 1, 2, 5
            {
                for (int e = e0 - 1; e <= e1; e++)
                    foreach (int m in new[] { 1, 2, 5 })
                        if (m * Math.Pow(10, e) is var v && v >= a * 0.999 && v <= b * 1.001) yield return v;
                yield break;
            }
            int passoE = Math.Max(1, (e1 - e0 + n - 1) / n);
            for (int e = e0; e <= e1; e += passoE) yield return Math.Pow(10, e);
            yield break;
        }
        double bruto = (b - a) / n, mag = Math.Pow(10, Math.Floor(Math.Log10(bruto)));
        double passo = new[] { 1.0, 2, 5, 10 }.First(m => m * mag >= bruto * 0.999) * mag;
        for (double v = Math.Ceiling(a / passo - 1e-9) * passo; v <= b + 1e-9 * passo; v += passo) yield return Math.Abs(v) < passo * 1e-6 ? 0 : v;
    }

    private static string Curto(double v) => v.ToString("0.####");
    private static string Potencia(double v)
    {
        const string sup = "⁰¹²³⁴⁵⁶⁷⁸⁹";
        int e = (int)Math.Round(Math.Log10(v));
        return "10" + (e < 0 ? "⁻" : "") + string.Concat(Math.Abs(e).ToString().Select(c => sup[c - '0']));
    }
}
