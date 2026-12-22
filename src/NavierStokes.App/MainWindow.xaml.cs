using System.IO;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace NavierStokes.App;

public partial class MainWindow : Window
{
    public MainWindow()
    {
        InitializeComponent();
        Closed += (_, _) => { Lab.Encerrar(); Milenio.Encerrar(); };
    }

    public async Task CapturarTudo(string pasta)
    {
        await Lab.Demonstrar(nome => Salvar(Path.Combine(pasta, nome + ".png")));
        Abas.SelectedIndex = 1;
        await Milenio.Demonstrar(nome => Salvar(Path.Combine(pasta, nome + ".png")));
    }

    private void Salvar(string arquivo)
    {
        var alvo = (FrameworkElement)Content;
        var bmp = new RenderTargetBitmap((int)alvo.ActualWidth + 16, (int)alvo.ActualHeight + 16, 96, 96, PixelFormats.Pbgra32);
        var fundo = new DrawingVisual();
        using (var dc = fundo.RenderOpen()) dc.DrawRectangle(Background, null, new Rect(0, 0, alvo.ActualWidth + 16, alvo.ActualHeight + 16));
        bmp.Render(fundo); bmp.Render(alvo);
        var png = new PngBitmapEncoder();
        png.Frames.Add(BitmapFrame.Create(bmp));
        using var f = File.Create(arquivo);
        png.Save(f);
    }
}
