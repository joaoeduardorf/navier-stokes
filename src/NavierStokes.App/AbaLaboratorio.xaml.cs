using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using NavierStokes.Core;
using NavierStokes.Gpu;

namespace NavierStokes.App;

public partial class AbaLaboratorio : UserControl
{
    private static readonly (string Nome, Vista Vista)[] NomesVistas =
    [
        ("Corante", Vista.Corante), ("Velocidade |u|", Vista.Rapidez), ("Vorticidade (rotação)", Vista.Vorticidade), ("Pressão p", Vista.Pressao),
        ("Termo: variação ∂u/∂t", Vista.TermoTempo), ("Termo: convecção (u·∇)u", Vista.TermoConveccao),
        ("Termo: pressão ∇p", Vista.TermoPressao), ("Termo: viscosidade ν∇²u", Vista.TermoViscoso),
    ];
    private static readonly int[] TamanhosMalha = [64, 96, 128, 192, 256, 384];

    private readonly Laboratorio _lab = new();
    private readonly Border[] _barras = new Border[4];
    private readonly Serie _s1 = new("", Color.FromRgb(0x1B, 0x6C, 0xA8)), _s2 = new("", Color.FromRgb(0xB8, 0x4A, 0x1F)), _s3 = new("", Color.FromRgb(0x0E, 0x7C, 0x66));
    private int _serie = -1;
    private double _limparAviso;
    private bool _montando = true;
    private Point _antes;
    private DateTime _antesT;

    private Cena CenaAtual => (Cena)Cenas.SelectedItem;
    private double ReAtual => CenaAtual.ReMin * Math.Pow(CenaAtual.ReMax / CenaAtual.ReMin, Reynolds.Value);

    public AbaLaboratorio()
    {
        InitializeComponent();
        MontarEquacao();
        Cenas.ItemsSource = Cena.Todas;
        Vistas.ItemsSource = NomesVistas.Select(v => v.Nome).ToList();
        Malhas.ItemsSource = TamanhosMalha.Select(n => $"{n} células na altura").ToList();
        Cenas.SelectedIndex = 0; Vistas.SelectedIndex = 0;         string? placa = AceleradorGpu.PlacaDisponivel();
        Gpu.IsEnabled = placa is not null; Gpu.IsChecked = placa is not null;
        Gpu.ToolTip = placa ?? "Nenhuma placa de vídeo compatível com DirectX 12 foi encontrada.";
        ToolTipService.SetShowOnDisabled(Gpu, true);
        Malhas.SelectedIndex = Array.IndexOf(TamanhosMalha, placa is null ? 96 : 192);
        _lab.UsarGpu(placa is not null);
        G1.Series.Add(_s1); G2.Series.Add(_s2); G3.Series.Add(_s3);

        Cenas.SelectionChanged += (_, _) => TrocarCena();
        Malhas.SelectionChanged += (_, _) => Recriar();
        Vistas.SelectionChanged += (_, _) => _lab.Vista = NomesVistas[Vistas.SelectedIndex].Vista;
        Reynolds.ValueChanged += (_, _) => { AtualizarRe(); if (!_montando) _lab.DefinirReynolds(ReAtual); };
        Tracos.Click += (_, _) => _lab.MostrarTracos = Tracos.IsChecked == true;
        Pausar.Click += (_, _) => { _lab.Rodando = !_lab.Rodando; Pausar.Content = _lab.Rodando ? "Pausar" : "Continuar"; };
        Gpu.Click += (_, _) => _lab.UsarGpu(Gpu.IsChecked == true);
        _lab.GpuDesligada += () => Dispatcher.BeginInvoke(() => Gpu.IsChecked = false);
        Reiniciar.Click += (_, _) => Recriar();
        _lab.Aviso += s => Dispatcher.BeginInvoke(() => { Avisos.Text = s; _limparAviso = Environment.TickCount64 + 6000; });

        Tela.Pressionado += (p, e) => { _antes = p; _antesT = DateTime.UtcNow; if (e.RightButton == MouseButtonState.Pressed) Pintar(p); };
        Tela.Movimento += AoMover;
        Tela.Solto += _lab.Soltar;
        Tela.Saiu += () => { _lab.Mouse(null); _lab.Soltar(); };
        CompositionTarget.Rendering += (_, _) => { if (_lab.PegarQuadro() is { } q) Mostrar(q); };
        TrocarCena();
    }

    public void Encerrar() => _lab.Dispose();

    /// <summary>A simulação só consome processador enquanto a aba está visível.</summary>
    protected override void OnPropertyChanged(DependencyPropertyChangedEventArgs e)
    {
        base.OnPropertyChanged(e);
        if (e.Property == IsVisibleProperty && _lab is not null) _lab.Rodando = IsVisible && (string)Pausar.Content == "Pausar";
    }

    private void MontarEquacao()
    {
        (string Simbolo, string Nome, Vista? Vista, Action<Fluido2D, bool>? Ligar)[] itens =
        [
            ("∂u/∂t", "variação", Vista.TermoTempo, null),
            ("+", "", null, null),
            ("(u·∇)u", "convecção", Vista.TermoConveccao, (f, l) => f.ComConveccao = l),
            ("=", "", null, null),
            ("−∇p", "pressão", Vista.TermoPressao, (f, l) => f.ComPressao = l),
            ("+", "", null, null),
            ("ν∇²u", "viscosidade", Vista.TermoViscoso, (f, l) => f.ComViscosidade = l),
            ("+", "", null, null),
            ("f", "seu mouse", null, null),
        ];
        int termo = 0;
        for (int c = 0; c < itens.Length; c++)
        {
            var it = itens[c];
            bool operador = it.Nome == "";
            Equacao.ColumnDefinitions.Add(new ColumnDefinition { Width = operador ? new GridLength(30) : new GridLength(it.Vista is null ? 0.6 : 1, GridUnitType.Star) });
            var simbolo = new TextBlock
            {
                Text = it.Simbolo, FontFamily = new FontFamily("Cambria Math"), FontSize = 25, LineHeight = 34,
                LineStackingStrategy = LineStackingStrategy.BlockLineHeight,
                HorizontalAlignment = HorizontalAlignment.Center, Foreground = (Brush)FindResource("Tinta"),
            };
            var pilha = new StackPanel();
            pilha.Children.Add(simbolo);
            if (it.Vista is { } vista)
            {
                var barra = new Border { Height = 5, CornerRadius = new(2.5), HorizontalAlignment = HorizontalAlignment.Left, Background = new SolidColorBrush(Color.FromRgb(0x1B, 0x6C, 0xA8)) };
                _barras[termo++] = barra;
                pilha.Children.Add(new Border { Height = 5, CornerRadius = new(2.5), Background = (Brush)FindResource("Fio"), Child = barra, Margin = new(6, 2, 6, 6) });
                simbolo.Cursor = Cursors.Hand;
                simbolo.ToolTip = "Clique para ver onde este termo age. A barra mostra a intensidade média dele agora.";
                simbolo.MouseLeftButtonDown += (_, _) => Vistas.SelectedIndex = Array.FindIndex(NomesVistas, v => v.Vista == vista);
            }
            else if (!operador) pilha.Children.Add(new Border { Height = 13 });
            if (it.Ligar is { } ligar)
            {
                var chave = new CheckBox { Content = it.Nome, IsChecked = true, HorizontalAlignment = HorizontalAlignment.Center, MinWidth = 0, ToolTip = "Desmarque para tirar este termo da equação." };
                chave.Click += (_, _) => { bool l = chave.IsChecked == true; simbolo.Opacity = l ? 1 : 0.3; _lab.Comandar(f => ligar(f, l)); };
                pilha.Children.Add(chave);
            }
            else if (!operador)
                pilha.Children.Add(new TextBlock { Text = it.Nome, HorizontalAlignment = HorizontalAlignment.Center, Margin = new(0, 7, 0, 0), Foreground = (Brush)FindResource("TintaSuave") });
            Grid.SetColumn(pilha, c);
            Equacao.Children.Add(pilha);
        }
    }

    private void TrocarCena()
    {
        _montando = true;
        var c = CenaAtual;
        OQueVer.Text = c.OQueVer; Experimente.Text = c.Experimente;
        Reynolds.Value = Math.Log(c.ReInicial / c.ReMin) / Math.Log(c.ReMax / c.ReMin);
        AtualizarRe();
        _montando = false;
        (G1.Titulo, G2.Titulo, G3.Titulo) = c.Aerodinamica
            ? ("Coeficiente de arrasto", "Coeficiente de sustentação", "Enstrofia ½∫ω²")
            : ("Energia cinética", "Enstrofia ½∫ω²", "Intensidade da convecção");
        G1.Formato = c.Aerodinamica ? "0.00" : "0.0000";
        Recriar();
    }

    private void Recriar() => _lab.TrocarCena(CenaAtual, ReAtual, TamanhosMalha[Malhas.SelectedIndex]);

    private void AtualizarRe()
    {
        double re = ReAtual;
        RotuloRe.Text = $"Número de Reynolds: {re:#,0}";
        RegimeRe.Text = $"Viscosidade ν = {CenaAtual.ViscosidadePara(re):0.#####}. " +
            (re < 50 ? "O atrito manda: escoamento calmo." : re < 1000 ? "Inércia e atrito disputam." : "A inércia manda: turbilhões finos, que a malha pode borrar.");
    }

    private void AoMover(Point p, MouseEventArgs e)
    {
        _lab.Mouse(p);
        if (e.RightButton == MouseButtonState.Pressed) { Pintar(p); return; }
        if (e.LeftButton != MouseButtonState.Pressed) return;
        var agora = DateTime.UtcNow;
        double dt = Math.Max((agora - _antesT).TotalSeconds, 0.004);
        _lab.Empurrar(p.X, p.Y, (p.X - _antes.X) / dt, (p.Y - _antes.Y) / dt);
        _antes = p; _antesT = agora;
    }

    private void Pintar(Point p) => _lab.Pincel(p.X, p.Y, Tela.RaioPincel, !Keyboard.Modifiers.HasFlag(ModifierKeys.Shift));

    private void Mostrar(Quadro q)
    {
        Tela.Mostrar(q);
        if (q.Serie != _serie)
        {
            _serie = q.Serie;
            foreach (var s in new[] { _s1, _s2, _s3 }) s.Pontos.Clear();
        }
        if (_limparAviso > 0 && Environment.TickCount64 > _limparAviso) { Avisos.Text = ""; _limparAviso = 0; }

        double maior = Math.Max(q.Termos.Max(), 1e-9);
        for (int t = 0; t < 4; t++)
            _barras[t].Width = Math.Max(0, ((FrameworkElement)_barras[t].Parent).ActualWidth * q.Termos[t] / maior);

        var v = _lab.Vista;
        Legenda.Visibility = v == Vista.Corante ? Visibility.Hidden : Visibility.Visible;
        if (v != Vista.Corante)
        {
            LegBarra.Fill = q.Minimo < 0 ? Divergente : Sequencial;
            LegMin.Text = q.Minimo.ToString("0.##"); LegMax.Text = q.Maximo.ToString("0.##");
        }
        Leitura.Text = q.Sonda is { } s0
            ? s0.Solido ? "Dentro do sólido: velocidade zero"
              : $"x {s0.X:0.00}  y {s0.Y:0.00}     |u| {s0.Rapidez:0.00}     ω {s0.Vorticidade:0.0}     p {s0.Pressao:0.00}"
            : $"t = {q.Tempo:0.0}     {q.Ritmo:0.00} unidade de tempo por segundo" + (q.Frequencia is { } st ? $"     Strouhal {st:0.00}" : "");

        bool aero = CenaAtual.Aerodinamica, novo = false;
        while (_lab.Amostras.TryDequeue(out var a))
        {
            // Nas cenas aerodinâmicas a partida súbita gera um pico de pressão que esmagaria a escala.
            if (a.Serie != _serie || (aero && a.Tempo < 0.4)) continue;
            Juntar(_s1, a.Tempo, aero ? a.Arrasto : a.Energia);
            Juntar(_s2, a.Tempo, aero ? a.Sustentacao : a.Enstrofia);
            Juntar(_s3, a.Tempo, aero ? a.Enstrofia : a.Conveccao);
            novo = true;
        }
        if (novo) { G1.InvalidateVisual(); G2.InvalidateVisual(); G3.InvalidateVisual(); }
    }

    private static readonly Brush Divergente = Paleta.Divergente.Degrade(), Sequencial = Paleta.Sequencial.Degrade();

    private static void Juntar(Serie s, double t, double y)
    {
        s.Pontos.Add(new Point(t, y));
        if (s.Pontos.Count > 420) s.Pontos.RemoveAt(0); // janela deslizante de ~12 unidades de tempo
    }

    /// <summary>Percorre cenas e vistas para o modo --captura.</summary>
    public async Task Demonstrar(Action<string> salvar)
    {
        (int Cena, int Vista, int Segundos, string Nome)[] roteiro =
        [
            (0, 0, 14, "cilindro-corante"), (0, 2, 1, "cilindro-vorticidade"), (0, 5, 1, "cilindro-conveccao"), (1, 3, 7, "asa-pressao"),
            (2, 1, 7, "degrau-velocidade"), (3, 0, 7, "cavidade-corante"), (4, 0, 6, "kelvin-helmholtz"), (5, 0, 4, "caixa-livre"),
        ];
        foreach (var r in roteiro)
        {
            if (Cenas.SelectedIndex != r.Cena) Cenas.SelectedIndex = r.Cena;
            Vistas.SelectedIndex = r.Vista;
            if (r.Cena == 5)
            {
                // Mesmos comandos que o mouse envia: um obstáculo e um empurrão para cima.
                _lab.Pincel(1.45, 0.5, 0.09, true);
                for (int k = 0; k < 10; k++) { _lab.Empurrar(0.95, 0.15 + 0.05 * k, 0, 1.5); await Task.Delay(100); }
                _lab.Soltar();
            }
            await Task.Delay(r.Segundos * 1000);
            salvar(r.Nome);
        }
    }
}
