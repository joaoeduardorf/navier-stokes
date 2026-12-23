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
        // Uso: NavierStokes.App --captura <pasta> [cenas|asa|calor|comparar|3d|vortices|tornado]  → percorre as telas, salva um PNG de cada e fecha.
        if (e.Args is ["--captura", var pasta, .. var parte])
        {
            Directory.CreateDirectory(pasta);
            await janela.Capturar(pasta, parte.FirstOrDefault());
            Shutdown();
        }
    }
}
