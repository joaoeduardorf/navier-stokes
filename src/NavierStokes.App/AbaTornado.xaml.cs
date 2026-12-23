using System.Diagnostics;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Threading;
using NavierStokes.Core;

namespace NavierStokes.App;

public partial class AbaTornado : UserControl
{
    private const int Malha = 96;
    private const double Ritmo = 1; // unidades de tempo por segundo
    private static readonly (string Nome, double Re)[] Turbulencias = [("Muita (vórtice suave)", 2000), ("Média", 5000), ("Pouca (vórtice fino)", 10000)];

    private readonly DispatcherTimer _relogio = new() { Interval = TimeSpan.FromMilliseconds(33) };
    private readonly WriteableBitmap _corte = new(2 * Malha, Malha, 96, 96, PixelFormats.Bgr32, null); // até r = 1 para cada lado
    private readonly int[] _px = new int[2 * Malha * Malha];
    private readonly Serie _vento = new("vento", Color.FromRgb(0x1B, 0x6C, 0xA8));
    private readonly List<(double T, double V)> _historia = [];
    private double _recorde;
    private CancellationTokenSource? _parar;
    private volatile Tuple<CancellationTokenSource, RetratoTornado>? _novo; // de qual simulação é, e o retrato
    private RetratoTornado? _atual;
    private volatile bool _pausado, _escondido;
    private double _reynolds = 5000;

    public AbaTornado()
    {
        InitializeComponent();
        Corte.Source = _corte;
        Cortes.ItemsSource = new[] { "Velocidade do vento", "Subida e descida", "Queda de pressão" };
        Cortes.SelectedIndex = 0;
        Viscosidades.ItemsSource = Turbulencias.Select(t => t.Nome).ToList();
        Viscosidades.SelectedIndex = 1;
        GVento.Series.Add(_vento);
        Rotular();
        Cortes.SelectionChanged += (_, _) => { if (_atual is { } q) DesenharCorte(q); };
        Viscosidades.SelectionChanged += (_, _) => Volatile.Write(ref _reynolds, Turbulencias[Viscosidades.SelectedIndex].Re);
        Rotacao.ValueChanged += (_, _) => { Rotular(); Recomecar(); };
        Cape.ValueChanged += (_, _) => { Rotular(); RefazerGrafico(); if (_atual is { } q) { DesenharCorte(q); Informar(q); } };
        Pausar.Click += (_, _) => { _pausado = !_pausado; Pausar.Content = _pausado ? "Continuar" : "Pausar"; };
        Reiniciar.Click += (_, _) => Recomecar();
        _relogio.Tick += (_, _) => Atualizar();
        // Só calcula enquanto a aba está à vista.
        IsVisibleChanged += (_, _) =>
        {
            _escondido = !IsVisible;
            if (_escondido) { _relogio.Stop(); return; }
            if (_parar is null) Recomecar();
            _relogio.Start();
        };
    }

    private double Kmh => Tornado.EscalaVento(Cape.Value) * 3.6;

    public void Encerrar() { _relogio.Stop(); _parar?.Cancel(); }

    private void Rotular()
    {
        RotuloRotacao.Text = $"Rotação do ar ao redor: {Rotacao.Value:0.00}";
        NotaRotacao.Text = Rotacao.Value < 0.005 ? "Sem rotação o ar só sobe: não há tornado."
            : Rotacao.Value < 0.045 ? "Pouca rotação: o vórtice demora a se formar e é fraco no chão."
            : Rotacao.Value < 0.13 ? "Rotação média: depois de formado, é quando o vento junto ao chão fica mais forte."
            : "Muita rotação: um pico curto, e depois o vórtice alarga e o ar quase não sobe pelo centro.";
        RotuloCape.Text = $"Energia da tempestade: {Cape.Value:#,0} J/kg";
    }

    private void Recomecar()
    {
        if (_parar is null && !IsVisible) return;
        _parar?.Cancel();
        var parar = _parar = new CancellationTokenSource();
        double rotacao = Rotacao.Value;
        _novo = null; _atual = null; _historia.Clear(); _vento.Pontos.Clear(); _recorde = 0;
        Vista.Reiniciar();
        new Thread(() => Simular(rotacao, parar)) { IsBackground = true, Name = "Tornado" }.Start();
    }

    private void Simular(double rotacao, CancellationTokenSource parar)
    {
        var t = new Tornado(Malha, rotacao, Volatile.Read(ref _reynolds));
        var relogio = Stopwatch.StartNew();
        double saldo = 0, antes = 0;
        while (!parar.IsCancellationRequested)
        {
            double agora = relogio.Elapsed.TotalSeconds;
            saldo = Math.Min(saldo + (agora - antes) * Ritmo, 0.1); antes = agora;
            if (_pausado || _escondido || saldo < 0.01) { Thread.Sleep(4); continue; }
            t.Fluido.Viscosidade = 1 / Volatile.Read(ref _reynolds);
            var limite = Stopwatch.StartNew();
            while (saldo > 0 && limite.ElapsedMilliseconds < 40) { double t0 = t.Fluido.Tempo; t.Fluido.Passo(); saldo -= t.Fluido.Tempo - t0; }
            var q = t.Fotografar();
            if (!parar.IsCancellationRequested) _novo = Tuple.Create(parar, q);
        }
    }

    private void Atualizar()
    {
        if (_novo is not { } novo) return;
        _novo = null;
        if (novo.Item1 != _parar) return; // retrato atrasado de uma simulação que já foi trocada
        var q = novo.Item2;
        _atual = q;
        Vista.Mostrar(q);
        DesenharCorte(q);
        _recorde = Math.Max(_recorde, q.VentoNoChao);
        if (_historia.Count == 0 || q.Tempo - _historia[^1].T >= 0.1)
        {
            _historia.Add((q.Tempo, q.VentoNoChao));
            if (_historia.Count > 1200) _historia.RemoveAt(0);
            RefazerGrafico();
        }
        Informar(q);
    }

    private void RefazerGrafico()
    {
        double e = Kmh;
        _vento.Pontos.Clear();
        _vento.Pontos.AddRange(_historia.Select(h => new Point(h.T, h.V * e)));
        GVento.InvalidateVisual();
    }

    private static string Categoria(double kmh) => Tornado.Fujita(kmh) is >= 0 and var f ? $"F{f}" : "abaixo de F0";

    private void Informar(RetratoTornado q)
    {
        double v = q.VentoNoChao * Kmh, r = _recorde * Kmh;
        Estado.Text = $"t = {q.Tempo:0.0}     vento perto do chão {v:0} km/h ({Categoria(v)})     máximo {r:0} km/h ({Categoria(r)})\n" +
                      "Nuvem: onde a pressão cai bastante. Pontos: detritos levados pelo vento. Arraste para girar.";
    }

    private void DesenharCorte(RetratoTornado q)
    {
        int modo = Cortes.SelectedIndex, nr = Malha;
        double e = Kmh, teto = modo == 2 ? 1.5 : 1.2;
        double Valor(int k) => modo switch
        {
            0 => Math.Sqrt(q.Radial[k] * q.Radial[k] + q.Giro[k] * q.Giro[k] + q.Vertical[k] * q.Vertical[k]),
            1 => q.Vertical[k],
            _ => q.Queda[k],
        };
        var pal = modo == 1 ? Paleta.Divergente : Paleta.Sequencial;
        for (int j = 0; j < Malha; j++)
            for (int i = 0; i < nr; i++)
            {
                double x = Valor(j * q.Nr + i) / teto;
                int cor = pal.Cor(modo == 1 ? 0.5 + 0.5 * x : x), linha = (Malha - 1 - j) * 2 * Malha;
                _px[linha + Malha + i] = _px[linha + Malha - 1 - i] = cor;
            }
        _corte.WritePixels(new Int32Rect(0, 0, 2 * Malha, Malha), _px, 2 * Malha * 4, 0);
        LegBarra.Fill = pal.Degrade();
        // Pressão: densidade do ar 1,1 kg/m³ × quadrado da velocidade; 100 Pa = 1 hPa.
        double fator = modo == 2 ? 1.1 * Math.Pow(e / 3.6, 2) / 100 : e;
        LegMin.Text = modo == 1 ? $"desce {teto * fator:0}" : "0";
        LegMax.Text = modo switch { 0 => $"{teto * fator:0} km/h", 1 => $"sobe {teto * fator:0} km/h", _ => $"{teto * fator:0} hPa" };
    }

    public async Task Demonstrar(Action<string> salvar)
    {
        await Task.Delay(45000);
        salvar("tornado");
        Cortes.SelectedIndex = 1;
        Rotacao.Value = 0.3;
        await Task.Delay(20000);
        salvar("tornado-largo");
        Rotacao.Value = 0;
        Cortes.SelectedIndex = 2;
        await Task.Delay(6000);
        salvar("tornado-sem-rotacao");
    }
}
