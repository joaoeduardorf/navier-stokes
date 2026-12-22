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
        ("Termo: empuxo f", Vista.TermoEmpuxo), ("Temperatura", Vista.Temperatura), // só nas cenas térmicas
    ];
    private const int VistasComuns = 8;
    private static readonly int[] TamanhosMalha = [64, 96, 128, 192, 256, 384];

    private readonly Laboratorio _lab = new();
    private static readonly Color CorA = Color.FromRgb(0x1B, 0x6C, 0xA8), CorB = Color.FromRgb(0xB8, 0x4A, 0x1F);
    private static readonly Color[] CoresGraficos = [CorA, CorB, Color.FromRgb(0x0E, 0x7C, 0x66)]; // sem comparação, uma por gráfico
    private static readonly Brush PincelA = new SolidColorBrush(CorA), PincelB = new SolidColorBrush(CorB);

    // Primeiro índice: 0 = simulação A, 1 = simulação B.
    private readonly Border[,] _barras = new Border[2, 5];
    private readonly CheckBox[,] _chaves = new CheckBox[2, 3];
    private readonly Serie[,] _series = new Serie[2, 3];
    private readonly List<Action<bool>> _aoComparar = [];
    // Curvas por ângulo: sustentação de A e de B, arrasto de A e a teoria.
    private readonly Serie _teoria = new("teoria sem descolar", Color.FromRgb(0x9A, 0xA5, 0xAE)) { LimiteConfiavel = 0 };
    private readonly Serie[] _polar = [new("", CorB) { Marcadores = true }, new("B", CorB) { Marcadores = true }];
    private readonly Serie _polarArrasto = new("arrasto", CorA) { Marcadores = true };
    private readonly int[] _curva = [-1, -1];
    private bool _varrendo;
    private int _serie = -1;
    private double _limparAviso;
    private bool _montando = true;
    private Point _antes;
    private DateTime _antesT;

    private Cena CenaAtual => (Cena)Cenas.SelectedItem;
    private bool Comparando => Comparar.IsChecked == true;
    private double ReA => ReDe(Reynolds);
    private double ReB => ReDe(ReynoldsB);
    private double ReDe(Slider s) => CenaAtual.ReMin * Math.Pow(CenaAtual.ReMax / CenaAtual.ReMin, s.Value);
    private double PosicaoDe(double re) => Math.Log(re / CenaAtual.ReMin) / Math.Log(CenaAtual.ReMax / CenaAtual.ReMin);

    public AbaLaboratorio()
    {
        InitializeComponent();
        MontarEquacao();
        Cenas.ItemsSource = Cena.Todas;
        Vistas.ItemsSource = NomesVistas.Take(VistasComuns).Select(v => v.Nome).ToList();
        Malhas.ItemsSource = TamanhosMalha.Select(n => $"{n} células na altura").ToList();
        Cenas.SelectedIndex = 0; Vistas.SelectedIndex = 0;
        string? placa = AceleradorGpu.PlacaDisponivel();
        Gpu.IsEnabled = placa is not null; Gpu.IsChecked = placa is not null;
        Gpu.ToolTip = placa ?? "Nenhuma placa de vídeo compatível com DirectX 12 foi encontrada.";
        ToolTipService.SetShowOnDisabled(Gpu, true);
        Malhas.SelectedIndex = Array.IndexOf(TamanhosMalha, placa is null ? 96 : 192);
        _lab.UsarGpu(placa is not null);
        Grafico[] graficos = [G1, G2, G3];
        for (int g = 0; g < 3; g++)
        {
            _series[0, g] = new("A", CoresGraficos[g]); _series[1, g] = new("B", CorB);
            graficos[g].Series.Add(_series[0, g]);
        }

        Cenas.SelectionChanged += (_, _) => TrocarCena();
        Malhas.SelectionChanged += (_, _) => Recriar();
        Vistas.SelectionChanged += (_, _) => { if (Vistas.SelectedIndex >= 0) _lab.Vista = NomesVistas[Vistas.SelectedIndex].Vista; };
        Reynolds.ValueChanged += (_, _) => { AtualizarRe(); if (!_montando) _lab.DefinirReynolds(0, ReA); };
        ReynoldsB.ValueChanged += (_, _) => { AtualizarRe(); if (!_montando) _lab.DefinirReynolds(1, ReB); };
        foreach (var s in new[] { Angulo, AnguloB }) { s.Minimum = Cena.AnguloMinimo; s.Maximum = Cena.AnguloMaximo; s.Value = Cena.AnguloInicial; }
        Angulo.ValueChanged += (_, _) => { AtualizarRe(); if (!_varrendo) _lab.DefinirAngulo(0, Angulo.Value); };
        AnguloB.ValueChanged += (_, _) => { AtualizarRe(); if (!_varrendo) _lab.DefinirAngulo(1, AnguloB.Value); };
        Varrer.Click += (_, _) => _lab.Varrer(_lab.Varrendo < 0);
        // Teoria do perfil fino: Cl = 2π sen α. Acima de ~12° a reta sairia muito do gráfico.
        for (int a = 0; a <= 12; a += 3) _teoria.Pontos.Add(new Point(a, 2 * Math.PI * Math.Sin(a * Math.PI / 180)));
        Comparar.Click += (_, _) => AlternarComparacao();
        Telas.SizeChanged += (_, _) => ArrumarTelas();
        Tracos.Click += (_, _) => _lab.MostrarTracos = Tracos.IsChecked == true;
        Pausar.Click += (_, _) => { _lab.Rodando = !_lab.Rodando; Pausar.Content = _lab.Rodando ? "Pausar" : "Continuar"; };
        Gpu.Click += (_, _) => _lab.UsarGpu(Gpu.IsChecked == true);
        _lab.GpuDesligada += () => Dispatcher.BeginInvoke(() => Gpu.IsChecked = false);
        Reiniciar.Click += (_, _) => Recriar();
        _lab.Aviso += s => Dispatcher.BeginInvoke(() => { Avisos.Text = s; _limparAviso = Environment.TickCount64 + 6000; });

        foreach (var (tela, outra) in new[] { (Tela, TelaB), (TelaB, Tela) })
        {
            tela.Pressionado += (p, e) => { _antes = p; _antesT = DateTime.UtcNow; if (e.RightButton == MouseButtonState.Pressed) Pintar(p); };
            tela.Movimento += AoMover;
            tela.Solto += _lab.Soltar;
            tela.Saiu += () => { _lab.Mouse(null); _lab.Soltar(); Tela.Apontar(null); TelaB.Apontar(null); };
            tela.RaioMudou += () => outra.RaioPincel = tela.RaioPincel;
        }
        (Tela.CorEtiqueta, TelaB.CorEtiqueta) = (PincelA, PincelB);
        CompositionTarget.Rendering += (_, _) => { if (_lab.PegarQuadros() is { } q) Mostrar(q); };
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
        (string Simbolo, string Nome, Vista? Vista, Termo? Termo)[] itens =
        [
            ("∂u/∂t", "variação", Vista.TermoTempo, null),
            ("+", "", null, null),
            ("(u·∇)u", "convecção", Vista.TermoConveccao, Termo.Conveccao),
            ("=", "", null, null),
            ("−∇p", "pressão", Vista.TermoPressao, Termo.Pressao),
            ("+", "", null, null),
            ("ν∇²u", "viscosidade", Vista.TermoViscoso, Termo.Viscosidade),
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
                for (int k = 0; k < 2; k++)
                {
                    var barra = new Border { Height = 5, CornerRadius = new(2.5), HorizontalAlignment = HorizontalAlignment.Left, Background = k == 0 ? PincelA : PincelB };
                    _barras[k, termo] = barra;
                    var trilho = new Border { Height = 5, CornerRadius = new(2.5), Background = (Brush)FindResource("Fio"), Child = barra, Margin = new(6, k == 0 ? 2 : 0, 6, k == 0 ? 6 : 5) };
                    pilha.Children.Add(trilho);
                    if (k == 1) MostrarSoComparando(trilho); else _aoComparar.Add(sim => trilho.Margin = new(6, 2, 6, sim ? 3 : 6));
                }
                termo++;
                simbolo.Cursor = Cursors.Hand;
                simbolo.ToolTip = "Clique para ver onde este termo age. A barra mostra a intensidade média dele agora.";
                simbolo.MouseLeftButtonDown += (_, _) => Vistas.SelectedIndex = Array.FindIndex(NomesVistas, v => v.Vista == vista);
            }
            else if (!operador)
            {
                // f: nas cenas térmicas é o empuxo, com barras; nas outras só existe enquanto o mouse empurra.
                var barras = new StackPanel { VerticalAlignment = VerticalAlignment.Top };
                for (int k = 0; k < 2; k++)
                {
                    _barras[k, 4] = new Border { Height = 5, CornerRadius = new(2.5), HorizontalAlignment = HorizontalAlignment.Left, Background = k == 0 ? PincelA : PincelB };
                    barras.Children.Add(new Border { Height = 5, CornerRadius = new(2.5), Background = (Brush)FindResource("Fio"), Child = _barras[k, 4], Margin = new(6, k == 0 ? 2 : 0, 6, k == 0 ? 3 : 5) });
                }
                var vao = new Border { Child = barras, Height = 13, ClipToBounds = true }; // mesma altura das barras dos outros termos
                pilha.Children.Add(vao);
                simbolo.MouseLeftButtonDown += (_, _) => { if (CenaAtual.Termica) Vistas.SelectedIndex = Array.FindIndex(NomesVistas, v => v.Vista == Vista.TermoEmpuxo); };
                _arrumarF = () =>
                {
                    bool termica = CenaAtual.Termica;
                    vao.Height = Comparando ? 20 : 13;
                    barras.Visibility = termica ? Visibility.Visible : Visibility.Hidden;
                    ((UIElement)barras.Children[1]).Visibility = Comparando ? Visibility.Visible : Visibility.Hidden;
                    ((TextBlock)pilha.Children[2]).Text = termica ? "empuxo do calor" : "seu mouse";
                    simbolo.Cursor = termica ? Cursors.Hand : null;
                };
            }
            if (it.Termo is { } t)
            {
                var linha = new StackPanel { Orientation = Orientation.Horizontal, HorizontalAlignment = HorizontalAlignment.Center };
                void Apagar() => simbolo.Opacity = Ligado(0, t) || (Comparando && Ligado(1, t)) ? 1 : 0.3;
                for (int k = 0; k < 2; k++)
                {
                    int qual = k;
                    var chave = new CheckBox { IsChecked = true, MinWidth = 0, ToolTip = "Desmarque para tirar este termo da equação." };
                    _chaves[k, (int)t] = chave;
                    chave.Click += (_, _) => { Apagar(); _lab.Ligar(qual, t, chave.IsChecked == true); AtualizarEtiquetas(); };
                    linha.Children.Add(chave);
                }
                var nome = new TextBlock { Text = it.Nome, VerticalAlignment = VerticalAlignment.Center, Foreground = (Brush)FindResource("TintaSuave") };
                linha.Children.Add(nome);
                MostrarSoComparando(nome); MostrarSoComparando(_chaves[1, (int)t]);
                _chaves[0, (int)t].Content = it.Nome;
                _aoComparar.Add(sim =>
                {
                    _chaves[0, (int)t].Content = sim ? Letra("A", PincelA) : it.Nome;
                    _chaves[1, (int)t].Content = Letra("B", PincelB);
                    _chaves[0, (int)t].Margin = _chaves[1, (int)t].Margin = new(0, 0, sim ? 10 : 0, 0);
                    Apagar();
                });
                pilha.Children.Add(linha);
            }
            else if (!operador)
                pilha.Children.Add(new TextBlock { Text = it.Nome, HorizontalAlignment = HorizontalAlignment.Center, Margin = new(0, 7, 0, 0), Foreground = (Brush)FindResource("TintaSuave") });
            Grid.SetColumn(pilha, c);
            Equacao.Children.Add(pilha);
        }
    }

    private Action _arrumarF = () => { };

    private static TextBlock Letra(string s, Brush cor) => new() { Text = s, Foreground = cor, FontWeight = FontWeights.SemiBold };
    private bool Ligado(int qual, Termo t) => _chaves[qual, (int)t].IsChecked == true;

    private void MostrarSoComparando(UIElement e)
    {
        e.Visibility = Visibility.Collapsed;
        _aoComparar.Add(sim => e.Visibility = sim ? Visibility.Visible : Visibility.Collapsed);
    }

    // ───────────── Comparação ─────────────

    private void AlternarComparacao()
    {
        bool sim = Comparando;
        foreach (var a in _aoComparar) a(sim);
        TelaB.Visibility = PainelB.Visibility = sim ? Visibility.Visible : Visibility.Collapsed;
        Grafico[] graficos = [G1, G2, G3];
        for (int g = 0; g < 3; g++)
        {
            _series[0, g].Cor = sim ? CorA : CoresGraficos[g];
            _series[1, g].Pontos.Clear();
            graficos[g].Series.Remove(_series[1, g]);
            if (sim) graficos[g].Series.Add(_series[1, g]);
            graficos[g].InvalidateVisual();
        }
        EscolherGraficos();
        ArrumarTelas();
        AtualizarRe();
        _lab.Comparar(sim);
    }

    /// <summary>Põe A e B lado a lado ou uma sobre a outra, conforme o que deixar as imagens maiores.</summary>
    private void ArrumarTelas()
    {
        double w = Telas.ActualWidth, h = Telas.ActualHeight, razao = _razao;
        bool empilhar = Comparando && Math.Min(w / razao, h / 2) > Math.Min(w / 2 / razao, h);
        (Telas.Rows, Telas.Columns) = !Comparando ? (1, 1) : empilhar ? (2, 1) : (1, 2);
        Tela.Margin = !Comparando ? new(0) : empilhar ? new(0, 0, 0, 5) : new(0, 0, 5, 0);
        TelaB.Margin = empilhar ? new(0, 5, 0, 0) : new(5, 0, 0, 0);
    }
    private double _razao = 2.5;

    /// <summary>Na asa, o terceiro gráfico mostra a curva por ângulo no lugar da enstrofia.</summary>
    private void EscolherGraficos()
    {
        bool asa = CenaAtual.ComAngulo, sim = Comparando;
        _arrumarF();
        PainelAngulo.Visibility = PainelAnguloB.Visibility = Varrer.Visibility = asa ? Visibility.Visible : Visibility.Collapsed;
        G3.Series.Clear();
        G3.Legenda = asa;
        if (asa)
        {
            G3.Titulo = sim ? "Sustentação por ângulo (graus)" : "Médias por ângulo (graus)";
            _polar[0].Nome = sim ? "A" : "sustentação"; _polar[0].Cor = sim ? CorA : CorB;
            G3.Series.Add(_teoria); G3.Series.Add(_polar[0]);
            G3.Series.Add(sim ? _polar[1] : _polarArrasto);
        }
        else
        {
            G3.Titulo = CenaAtual.Aerodinamica ? "Enstrofia ½∫ω²" : "Intensidade da convecção";
            G3.Series.Add(_series[0, 2]);
            if (sim) G3.Series.Add(_series[1, 2]);
        }
        G3.InvalidateVisual();
    }

    private void AtualizarEtiquetas()
    {
        string Texto(int k, double re) => $"{"AB"[k]}   {CenaAtual.SiglaControle} {re:#,0}" + (CenaAtual.ComAngulo ? $", {(k == 0 ? Angulo : AnguloB).Value:0.#}°" : "") + string.Concat(
            new[] { (Termo.Conveccao, "convecção"), (Termo.Pressao, "pressão"), (Termo.Viscosidade, "viscosidade") }
                .Where(t => !Ligado(k, t.Item1)).Select(t => $", sem {t.Item2}"));
        Tela.Etiqueta = Comparando ? Texto(0, ReA) : "";
        TelaB.Etiqueta = Texto(1, ReB);
        Tela.InvalidateVisual(); TelaB.InvalidateVisual();
    }

    private void TrocarCena()
    {
        _montando = true;
        var c = CenaAtual;
        OQueVer.Text = c.OQueVer; Experimente.Text = c.Experimente;
        Reynolds.Value = PosicaoDe(c.ReInicial); ReynoldsB.Value = PosicaoDe(c.ReComparar);
        AtualizarRe();
        _montando = false;
        (G1.Titulo, G2.Titulo) = c.Aerodinamica ? ("Coeficiente de arrasto", "Coeficiente de sustentação") : ("Energia cinética", c.Termica ? "Nusselt: calor transportado" : "Enstrofia ½∫ω²");
        // Temperatura é a vista natural das cenas térmicas e não existe nas outras.
        int vista = c.Termica ? NomesVistas.Length - 1 : Math.Min(Vistas.SelectedIndex, NomesVistas.Length);
        if (!c.Termica && vista >= VistasComuns) vista = 0;
        Vistas.ItemsSource = NomesVistas.Take(c.Termica ? NomesVistas.Length : VistasComuns).Select(v => v.Nome).ToList();
        Vistas.SelectedIndex = vista;
        EscolherGraficos();
        G1.Formato = c.Aerodinamica ? "0.00" : "0.0000";
        Recriar();
    }

    private void Recriar() => _lab.TrocarCena(CenaAtual, ReA, ReB, TamanhosMalha[Malhas.SelectedIndex]);

    private void AtualizarRe()
    {
        RotuloRe.Text = Comparando ? $"{CenaAtual.NomeControle} de A: {ReA:#,0}" : $"Número de {CenaAtual.NomeControle}: {ReA:#,0}";
        RotuloRe.Foreground = Comparando ? PincelA : (Brush)FindResource("Tinta");
        RotuloReB.Text = $"{CenaAtual.NomeControle} de B: {ReB:#,0}"; RotuloReB.Foreground = PincelB;
        RegimeRe.Text = Regime(ReA); RegimeReB.Text = Regime(ReB);
        RotuloAngulo.Text = $"Ângulo de ataque{(Comparando ? " de A" : "")}: {Angulo.Value:0.#}°"; RotuloAngulo.Foreground = RotuloRe.Foreground;
        RotuloAnguloB.Text = $"Ângulo de ataque de B: {AnguloB.Value:0.#}°"; RotuloAnguloB.Foreground = PincelB;
        AtualizarEtiquetas();
    }

    private string Regime(double re) =>
        $"Viscosidade ν = {CenaAtual.ViscosidadePara(re):0.#####}. " +
        (CenaAtual.Termica ? re < 1708 ? "O calor só se difunde: nada se move." : re < 1e5 ? "O empuxo vence: rolos regulares." : "Plumas finas, que a malha pode borrar." :
        re < 50 ? "O atrito manda: escoamento calmo." : re < 1000 ? "Inércia e atrito disputam." : "A inércia manda: turbilhões finos, que a malha pode borrar.");

    private void AoMover(Point p, MouseEventArgs e)
    {
        _lab.Mouse(p);
        Tela.Apontar(p); TelaB.Apontar(p);
        if (e.RightButton == MouseButtonState.Pressed) { Pintar(p); return; }
        if (e.LeftButton != MouseButtonState.Pressed) return;
        var agora = DateTime.UtcNow;
        double dt = Math.Max((agora - _antesT).TotalSeconds, 0.004);
        _lab.Empurrar(p.X, p.Y, (p.X - _antes.X) / dt, (p.Y - _antes.Y) / dt);
        _antes = p; _antesT = agora;
    }

    private void Pintar(Point p) => _lab.Pincel(p.X, p.Y, Tela.RaioPincel, !Keyboard.Modifiers.HasFlag(ModifierKeys.Shift));

    private void Mostrar(Quadro[] quadros)
    {
        // Ao ligar ou desligar a comparação, ainda pode chegar um quadro do modo anterior.
        if (quadros.Length != (Comparando ? 2 : 1)) return;
        var q = quadros[0];
        if (_razao != q.Largura / q.Altura) { _razao = q.Largura / q.Altura; ArrumarTelas(); }
        Tela.Mostrar(q);
        if (Comparando) TelaB.Mostrar(quadros[1]);
        if (q.Serie != _serie)
        {
            _serie = q.Serie;
            foreach (var s in _series) s.Pontos.Clear();
        }
        if (_limparAviso > 0 && Environment.TickCount64 > _limparAviso) { Avisos.Text = ""; _limparAviso = 0; }

        if (CenaAtual.ComAngulo) MostrarAngulos(quadros);

        for (int k = 0; k < quadros.Length; k++)
        {
            double[] termos = quadros[k].Termos;
            double maior = Math.Max(termos.Max(), 1e-9);
            for (int t = 0; t < 5; t++)
                _barras[k, t].Width = Math.Max(0, ((FrameworkElement)_barras[k, t].Parent).ActualWidth * termos[t] / maior);
        }

        var v = _lab.Vista;
        Legenda.Visibility = v == Vista.Corante ? Visibility.Hidden : Visibility.Visible;
        if (v != Vista.Corante)
        {
            LegBarra.Fill = q.Minimo < 0 || v == Vista.Temperatura ? Divergente : Sequencial;
            LegMin.Text = q.Minimo.ToString("0.##"); LegMax.Text = q.Maximo.ToString("0.##");
        }
        // Um valor de cada simulação, ou só o número quando não há comparação.
        string Valores(Func<Quadro, string> valor) => Comparando ? $"A {valor(quadros[0])}  B {valor(quadros[1])}" : valor(q);
        Leitura.Text = q.Sonda is { } s0
            ? s0.Solido ? "Dentro do sólido: velocidade zero"
              : $"x {s0.X:0.00}  y {s0.Y:0.00}     |u| {Valores(c => $"{c.Sonda?.Rapidez:0.00}")}     ω {Valores(c => $"{c.Sonda?.Vorticidade:0.0}")}     p {Valores(c => $"{c.Sonda?.Pressao:0.00}")}"
            : $"t = {q.Tempo:0.0}     {q.Ritmo:0.00} unidade de tempo por segundo"
              + (quadros.Any(c => c.Frequencia is not null) ? $"     Strouhal {Valores(c => c.Frequencia is { } st ? $"{st:0.00}" : "–")}" : "");

        bool aero = CenaAtual.Aerodinamica, novo = false;
        while (_lab.Amostras.TryDequeue(out var a))
        {
            // Nas cenas aerodinâmicas a partida súbita gera um pico de pressão que esmagaria a escala.
            if (a.Serie != _serie || a.Qual >= quadros.Length || (aero && a.Tempo < 0.4)) continue;
            Juntar(_series[a.Qual, 0], a.Tempo, aero ? a.Arrasto : a.Energia);
            Juntar(_series[a.Qual, 1], a.Tempo, aero ? a.Sustentacao : CenaAtual.Termica ? a.Nusselt : a.Enstrofia);
            Juntar(_series[a.Qual, 2], a.Tempo, aero ? a.Enstrofia : a.Conveccao);
            novo = true;
        }
        if (novo) { G1.InvalidateVisual(); G2.InvalidateVisual(); G3.InvalidateVisual(); }
    }

    private void MostrarAngulos(Quadro[] quadros)
    {
        int passo = _lab.Varrendo;
        bool varrendo = passo >= 0;
        if (varrendo && !_varrendo) _anguloAntes = (Angulo.Value, AnguloB.Value);
        bool acabou = !varrendo && _varrendo;
        _varrendo = varrendo;
        Angulo.IsEnabled = AnguloB.IsEnabled = !varrendo;
        Varrer.Content = varrendo ? $"Parar varredura ({passo + 1} de {Laboratorio.AngulosVarredura.Length})" : "Varrer ângulos";
        // Durante a varredura os controles só acompanham; no fim, voltam ao ângulo que a pessoa tinha escolhido.
        if (varrendo) Angulo.Value = AnguloB.Value = quadros[0].Angulo;
        else if (acabou) (Angulo.Value, AnguloB.Value) = _anguloAntes;

        bool novo = false;
        for (int k = 0; k < quadros.Length; k++)
        {
            if (_curva[k] == quadros[k].Curva) continue;
            _curva[k] = quadros[k].Curva; _polar[k].Pontos.Clear(); novo = true;
            if (k == 0) _polarArrasto.Pontos.Clear();
        }
        while (_lab.Polar.TryDequeue(out var p))
        {
            if (p.Qual >= quadros.Length || p.Curva != _curva[p.Qual]) continue;
            Marcar(_polar[p.Qual], p.Angulo, p.Sustentacao);
            if (p.Qual == 0) Marcar(_polarArrasto, p.Angulo, p.Arrasto);
            novo = true;
        }
        if (novo) G3.InvalidateVisual();

        // Um ponto por ângulo, em ordem; medir de novo atualiza o que já existe.
        static void Marcar(Serie s, double angulo, double y)
        {
            int i = s.Pontos.FindIndex(q => q.X >= angulo);
            if (i >= 0 && s.Pontos[i].X == angulo) s.Pontos[i] = new Point(angulo, y);
            else s.Pontos.Insert(i < 0 ? s.Pontos.Count : i, new Point(angulo, y));
        }
    }
    private (double A, double B) _anguloAntes;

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

    public async Task DemonstrarAsa(Action<string> salvar)
    {
        async Task Varredura(string nome)
        {
            Varrer.RaiseEvent(new RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));
            await Task.Delay(1000);
            while (_lab.Varrendo is >= 0 and < 9) await Task.Delay(100);
            salvar(nome + "-durante");
            while (_lab.Varrendo >= 0) await Task.Delay(100);
            await Task.Delay(500);
            salvar(nome);
        }
        Malhas.SelectedIndex = Array.IndexOf(TamanhosMalha, 96);
        Cenas.SelectedIndex = 1; Vistas.SelectedIndex = 3;
        await Varredura("asa-varredura");
        Malhas.SelectedIndex = Array.IndexOf(TamanhosMalha, 64);
        Comparar.IsChecked = true; AlternarComparacao();
        ReynoldsB.Value = PosicaoDe(200);
        await Task.Delay(500);
        await Varredura("asa-varredura-comparada");
        Comparar.IsChecked = false; AlternarComparacao();
    }

    public async Task DemonstrarCalor(Action<string> salvar)
    {
        Malhas.SelectedIndex = Array.IndexOf(TamanhosMalha, 128);
        Cenas.SelectedIndex = CenaTermica;
        await Task.Delay(24000);
        salvar("calor-temperatura");
        Vistas.SelectedIndex = Array.FindIndex(NomesVistas, v => v.Vista == Vista.TermoEmpuxo);
        await Task.Delay(1000);
        salvar("calor-empuxo");
        Comparar.IsChecked = true; AlternarComparacao();
        Vistas.SelectedIndex = NomesVistas.Length - 1;
        await Task.Delay(24000);
        salvar("calor-comparado");
        Comparar.IsChecked = false; AlternarComparacao();
        Cenas.SelectedIndex = 0; // ao sair da cena, a vista de temperatura não pode sobrar
        await Task.Delay(1000);
        salvar("calor-depois");
    }
    private static int CenaTermica => Cena.Todas.ToList().FindIndex(c => c.Termica);

    public async Task DemonstrarComparacao(Action<string> salvar)
    {
        void Clicar(CheckBox c) { c.IsChecked = c.IsChecked != true; c.RaiseEvent(new RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent)); }
        Cenas.SelectedIndex = 0; Vistas.SelectedIndex = 0;
        Malhas.SelectedIndex = Array.IndexOf(TamanhosMalha, 128);
        Clicar(Comparar);
        await Task.Delay(20000);
        salvar("comparar-cilindro");
        Cenas.SelectedIndex = 3; Vistas.SelectedIndex = 1;
        ReynoldsB.Value = Reynolds.Value;
        Clicar(_chaves[1, (int)Termo.Conveccao]);
        await Task.Delay(9000);
        salvar("comparar-cavidade-sem-conveccao");
        Clicar(_chaves[1, (int)Termo.Conveccao]);
        Clicar(Comparar);
        await Task.Delay(500);
        salvar("depois-de-comparar");
    }
}
