using System.Windows.Media;

namespace NavierStokes.App;

/// <summary>Mapa de cores tabelado a partir de alguns pontos de controle.</summary>
public sealed class Paleta
{
    public readonly int[] Tabela = new int[256];

    private Paleta(params uint[] pontos)
    {
        for (int i = 0; i < 256; i++)
        {
            double t = i / 255.0 * (pontos.Length - 1);
            int a = Math.Min((int)t, pontos.Length - 2);
            t -= a;
            int Canal(int d) => (int)Math.Round(((pontos[a] >> d) & 255) * (1 - t) + ((pontos[a + 1] >> d) & 255) * t);
            Tabela[i] = Empacotar(Canal(16), Canal(8), Canal(0));
        }
    }

    public static int Empacotar(int r, int g, int b) => unchecked((int)0xFF000000) | r << 16 | g << 8 | b;
    /// <param name="t">0 a 1.</param>
    public int Cor(double t) => Tabela[(int)(Math.Clamp(t, 0, 1) * 255)];

    public Brush Degrade()
    {
        var g = new LinearGradientBrush { StartPoint = new(0, 0), EndPoint = new(1, 0) };
        for (int i = 0; i < 256; i += 15)
            g.GradientStops.Add(new GradientStop(Color.FromRgb((byte)(Tabela[i] >> 16), (byte)(Tabela[i] >> 8), (byte)Tabela[i]), i / 255.0));
        g.Freeze();
        return g;
    }

    /// <summary>Grandezas de 0 para cima (rapidez, módulo dos termos).</summary>
    public static readonly Paleta Sequencial = new(0x440154, 0x46327E, 0x365C8D, 0x277F8E, 0x1FA187, 0x4AC16D, 0xA0DA39, 0xFDE725);
    /// <summary>Grandezas com sinal (vorticidade, pressão); o meio claro é zero.</summary>
    public static readonly Paleta Divergente = new(0x0B2A5B, 0x2166AC, 0x67A9CF, 0xD1E5F0, 0xF6F6F4, 0xFDDBC7, 0xEF8A62, 0xB2182B, 0x5F0A1C);
    /// <summary>Brilho sobre fundo escuro (volume 3D).</summary>
    public static readonly Paleta Fogo = new(0x0A1220, 0x3B1B5E, 0x8C2369, 0xDB503B, 0xFBA40A, 0xFCFFC4);
}
