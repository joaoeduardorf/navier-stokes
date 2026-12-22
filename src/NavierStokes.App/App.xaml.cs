using System.IO;
using System.Windows;

namespace NavierStokes.App;

public partial class App : Application
{
    protected override async void OnStartup(StartupEventArgs e)
    {
        base.OnStartup(e);
        var janela = new MainWindow();
        janela.Show();
        // Uso: NavierStokes.App --captura <pasta>  → percorre as cenas, salva um PNG de cada e fecha.
        if (e.Args is ["--captura", var pasta])
        {
            Directory.CreateDirectory(pasta);
            await janela.CapturarTudo(pasta);
            Shutdown();
        }
    }
}
