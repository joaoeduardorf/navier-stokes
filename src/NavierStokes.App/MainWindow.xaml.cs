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
        Closed += (_, _) => { Lab.Encerrar(); Milenio.Encerrar(); AbaDoTornado.Encerrar(); };
    }

    /// <param name="parte">cenas, asa, calor, comparar, 3d, vortices ou tornado; sem ele, captura tudo.</param>
    public async Task Capturar(string pasta, string? parte)
    {
        void Guardar(string nome) => Salvar(Path.Combine(pasta, nome + ".png"));
        if (parte is null or "cenas") await Lab.Demonstrar(Guardar);
        if (parte is null or "asa") await Lab.DemonstrarAsa(Guardar);
        if (parte is null or "calor") await Lab.DemonstrarCalor(Guardar);
        if (parte is null or "comparar") await Lab.DemonstrarComparacao(Guardar);
        if (parte is null or "tornado")
        {
            await Task.Delay(1000); // deixa a primeira aba aparecer, para ela pausar ao sair
            Abas.SelectedIndex = 2;
            await AbaDoTornado.Demonstrar(Guardar);
        }
        if (parte is not (null or "3d" or "vortices")) return;
        Abas.SelectedIndex = 1;
        if (parte is not "vortices") await Milenio.Demonstrar(Guardar);
        if (parte is not "3d") await Milenio.DemonstrarVortices(Guardar);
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
