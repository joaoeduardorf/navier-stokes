using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using NavierStokes.Core;

namespace NavierStokes.App;

public partial class AbaMilenio : UserControl
{
    private sealed record Retrato(int N, float[] Campo, double Tempo, double WMax, double Energia, double[] Espectro, bool Resolvido);

    private static readonly (string Nome, string Sigla, double Re)[] Casos =
        [("Reynolds 100", "Re 100", 100), ("Reynolds 400", "Re 400", 400), ("Reynolds 1600", "Re 1600", 1600), ("Sem viscosidade (Euler)", "Euler", double.PositiveInfinity)];
    private static readonly int[] Tamanhos = [32, 64, 128];
    private static readonly Color[] Cores =
        [Color.FromRgb(0x1B, 0x6C, 0xA8), Color.FromRgb(0xC2, 0x55, 0x1E), Color.FromRgb(0x0E, 0x7C, 0x66), Color.FromRgb(0x8A, 0x3F, 0x8F), Color.FromRgb(0x8C, 0x6D, 0x00), Color.FromRgb(0x4A, 0x55, 0x60)];
    private CancellationTokenSource? _parar;
    private double _teto, _tempoFinal, _energiaInicial;
    private Condicao3D Comeco => Condicao3D.Todas[Comecos.SelectedIndex];

    public AbaMilenio()
    {
        InitializeComponent();
        Res.ItemsSource = Casos.Select(c => c.Nome).ToList();
        Malhas.ItemsSource = new[] { "32³ (rápida)", "64³", "128³ (lenta, usa cerca de 700 MB)" };
        Res.SelectedIndex = 1; Malhas.SelectedIndex = 1;
        Iniciar.Click += async (_, _) => { if (_parar is null) await Correr(); else _parar.Cancel(); };
        Limpar.Click += (_, _) => { GVort.Series.Clear(); GVort.InvalidateVisual(); };
        Comecos.ItemsSource = Condicao3D.Todas.Select(c => c.Nome).ToList();
        Comecos.SelectionChanged += (_, _) => MostrarComeco();
        Comecos.SelectedIndex = 0;
    }

    private void MostrarComeco()
    {
        Descricao.Text = Comeco.Descricao;
        var f = Comeco.Criar(32, 100);
        Cubo.Mostrar(f.ModuloVorticidade, 32, f.VorticidadeMaxima);
        Estado.Text = "Estado inicial. O brilho mostra onde o fluido gira mais; arraste para girar o cubo.\nO cubo se repete em todas as direções: o que sai por um lado volta pelo lado oposto.";
    }

    private void Travar(bool rodando)
    {
        Iniciar.Content = rodando ? "Parar" : "Iniciar simulação";
        Limpar.IsEnabled = Res.IsEnabled = Malhas.IsEnabled = Comecos.IsEnabled = !rodando;
    }

    public void Encerrar() => _parar?.Cancel();

    private async Task Correr()
    {
        var comeco = Comeco;
        var (_, sigla, re) = Casos[Res.SelectedIndex];
        int n = Tamanhos[Malhas.SelectedIndex];
        using var parar = new CancellationTokenSource();
        _parar = parar;
        Travar(true);
        if (GVort.Series.Count == Cores.Length) GVort.Series.RemoveAt(0);
        var cor = Cores.First(c => GVort.Series.All(s => s.Cor != c));
        var serie = new Serie($"{comeco.Nome}, {sigla}, {n}³", cor);
        GVort.Series.Add(serie);
        GEsp.Series.Clear();
        var espectro = new Serie("agora", cor);
        var lei = new Serie("lei de Kolmogorov, k^(−5/3)", Color.FromRgb(0x9A, 0xA5, 0xAE));
        GEsp.Series.Add(espectro); GEsp.Series.Add(lei);
        _teto = _energiaInicial = 0;
        _tempoFinal = comeco.TempoFinal;
        Estado.Text = "Preparando a malha…";

        // IProgress leva cada retrato para a thread da interface; o semáforo impede que eles se acumulem.
        using var vez = new SemaphoreSlim(1);
        var progresso = new Progress<Retrato>(r =>
        {
            Mostrar(r, serie, espectro, lei);
            try { vez.Release(); } catch (ObjectDisposedException) { }
        });
        try
        {
            await Task.Run(() =>
            {
                var f = comeco.Criar(n, re);
                while (f.Tempo < comeco.TempoFinal && !parar.IsCancellationRequested)
                {
                    // O campo |ω| é medido no início do passo; guarda o tempo correspondente.
                    double t = f.Tempo;
                    var (en, esp, ok) = (f.Energia, f.Espectro, f.Resolvido);
                    f.Passo();
                    // Espera a tela consumir o retrato anterior; sai sem exceção se o usuário parar.
                    while (!vez.Wait(50)) if (parar.IsCancellationRequested) return;
                    ((IProgress<Retrato>)progresso).Report(new(n, (float[])f.ModuloVorticidade.Clone(), t, f.VorticidadeMaxima, en, esp, ok));
                }
            });
            await vez.WaitAsync(2000); // espera o último retrato ser desenhado
        }
        finally
        {
            _parar = null;
            Travar(false);
        }
    }

    private void Mostrar(Retrato r, Serie serie, Serie espectro, Serie lei)
    {
        serie.Pontos.Add(new Point(r.Tempo, r.WMax));
        if (!r.Resolvido) serie.LimiteConfiavel ??= r.Tempo;
        espectro.Pontos.Clear(); lei.Pontos.Clear();
        double maior = r.Espectro.Max();
        for (int k = 1; k < r.Espectro.Length; k++)
        {
            if (r.Espectro[k] > 1e-10) espectro.Pontos.Add(new Point(k, r.Espectro[k]));
            lei.Pontos.Add(new Point(k, maior * Math.Pow(k / 2.0, -5.0 / 3)));
        }
        if (_energiaInicial == 0) _energiaInicial = r.Energia;
        _teto = _teto == 0 ? r.WMax : _teto + 0.1 * (r.WMax - _teto);
        Cubo.Mostrar(r.Campo, r.N, _teto * 0.85);
        GVort.InvalidateVisual(); GEsp.InvalidateVisual();
        Estado.Text = $"t = {r.Tempo:0.00} de {_tempoFinal:0}     vorticidade máxima {r.WMax:0.0}     energia {r.Energia / _energiaInicial:0%} da inicial\n" +
            (serie.LimiteConfiavel is { } l ? $"Desde t = {l:0.0} a malha não enxerga as menores estruturas: resultado não confiável." : "A malha ainda resolve todas as escalas.");
    }

    public async Task Demonstrar(Action<string> salvar)
    {
        Res.SelectedIndex = 0; Malhas.SelectedIndex = 0;
        await Correr();
        Res.SelectedIndex = 1; Malhas.SelectedIndex = 1;
        await Correr();
        await Task.Delay(300);
        salvar("milenio-3d");
    }

    public async Task DemonstrarVortices(Action<string> salvar)
    {
        Malhas.SelectedIndex = 1; Res.SelectedIndex = 1;
        foreach (var (indice, nome) in new[] { (1, "tubos"), (2, "aneis"), (3, "no") })
        {
            Comecos.SelectedIndex = indice;
            await Task.Delay(300);
            salvar($"vortices-{nome}-inicio");
            await Correr();
            await Task.Delay(300);
            salvar($"vortices-{nome}");
        }
    }
}
