using ComputeSharp;
using NavierStokes.Core;

namespace NavierStokes.Gpu;

/// <summary>
/// Avança um <see cref="Fluido2D"/> na placa de vídeo. O Fluido2D continua dono do estado: antes de cada lote
/// a GPU recebe o que mudou na CPU (mouse, pincel, cena), e ao fim devolve velocidade, pressão, corante e temperatura.
/// </summary>
public sealed class AceleradorGpu : IDisposable
{
    private readonly GraphicsDevice _gpu;
    private readonly Fluido2D _f;
    private readonly int _n, _nx, _ny, _s, _lados, _periodico, _u0, _u1;
    private readonly (int Nx, int Ny, int Inicio)[] _niveis;
    private readonly List<IDisposable> _recursos = [];

    private ReadWriteBuffer<float> _u, _v, _u1b, _v1b, _u2b, _v2b;
    private ReadWriteBuffer<float4> _cor, _corTmp;
    private readonly ReadWriteBuffer<float> _x, _b;
    private readonly ReadOnlyBuffer<float> _leste, _norte, _inv, _fx, _fy;
    private readonly ReadOnlyBuffer<float4> _geoU, _geoV;
    private readonly ReadOnlyBuffer<float4> _entrada;
    private readonly ReadWriteBuffer<float> _pacote;
    private readonly ReadBackBuffer<float> _leitura;
    private readonly float[] _tmp, _tmpP, _tmpPacote;
    private readonly float4[] _tmpCor, _tmpGeo;
    private int _versaoEstado = -1, _versaoGeometria = -1;
    private bool _forcaNaGpu;
    /// <summary>O ComputeSharp falha se duas threads preparam o mesmo shader pela primeira vez ao mesmo tempo.</summary>
    private static readonly Lock Trava = new();

    /// <summary>Ciclos de multigrid por projeção; ajustado conforme a divergência medida ao fim de cada lote.</summary>
    public int Ciclos { get; private set; } = 3;
    public double DivergenciaMaxima { get; private set; }
    public string Nome => _gpu.Name;

    /// <summary>Placa de vídeo real (não o emulador do Windows), ou null se não houver.</summary>
    public static string? PlacaDisponivel()
    {
        try { var g = GraphicsDevice.GetDefault(); return g.IsHardwareAccelerated ? g.Name : null; }
        catch (Exception) { return null; }
    }

    public AceleradorGpu(Fluido2D f)
    {
        _gpu = GraphicsDevice.GetDefault(); _f = f;
        (_nx, _ny, _s, _n) = (f.Nx, f.Ny, f.S, f.U.Length);
        _lados = (int)f.Lados; _periodico = f.Lados == Lateral.Periodica ? 1 : 0;
        (_u0, _u1) = f.FaixaU;

        int total = 0;
        _niveis = [.. f.Solver.Tamanhos.Select(t => { int o = total; total += (t.Nx + 2) * (t.Ny + 2); return (t.Nx, t.Ny, o); })];

        ReadWriteBuffer<float> RW(int n) => Guardar(_gpu.AllocateReadWriteBuffer<float>(n, AllocationMode.Clear));
        ReadOnlyBuffer<T> RO<T>(int n) where T : unmanaged => Guardar(_gpu.AllocateReadOnlyBuffer<T>(n, AllocationMode.Clear));
        (_u, _v, _u1b, _v1b, _u2b, _v2b) = (RW(_n), RW(_n), RW(_n), RW(_n), RW(_n), RW(_n));
        (_x, _b) = (RW(total), RW(total));
        (_leste, _norte, _inv) = (RO<float>(total), RO<float>(total), RO<float>(total));
        (_fx, _fy) = (RO<float>(_n), RO<float>(_n));
        (_geoU, _geoV) = (RO<float4>(_n), RO<float4>(_n));
        _cor = Guardar(_gpu.AllocateReadWriteBuffer<float4>(_nx * _ny)); _corTmp = Guardar(_gpu.AllocateReadWriteBuffer<float4>(_nx * _ny));
        _entrada = RO<float4>(_ny);
        int pacote = 2 * _n + f.Solver.P.Length + 4 * _nx * _ny;
        _pacote = RW(pacote); _leitura = Guardar(_gpu.AllocateReadBackBuffer<float>(pacote)); _tmpPacote = new float[pacote];
        _tmp = new float[_n]; _tmpP = new float[total]; _tmpGeo = new float4[_n]; _tmpCor = new float4[_nx * _ny];
    }

    private T Guardar<T>(T r) where T : IDisposable { _recursos.Add(r); return r; }

    // ───────────── CPU → GPU ─────────────

    private float[] Simples(double[] a) { for (int k = 0; k < a.Length; k++) _tmp[k] = (float)a[k]; return _tmp; }

    private void Enviar()
    {
        if (_versaoGeometria != _f.VersaoGeometria)
        {
            _versaoGeometria = _f.VersaoGeometria;
            void Geometria((double[] Abertura, double[] Atrito, byte[] Parede) g, ReadOnlyBuffer<float4> b)
            {
                for (int k = 0; k < _n; k++) _tmpGeo[k] = new((float)g.Abertura[k], (float)g.Atrito[k], g.Parede[k], 0);
                b.CopyFrom(_tmpGeo);
            }
            Geometria(_f.GeometriaU, _geoU); Geometria(_f.GeometriaV, _geoV);
            for (int campo = 0; campo < 3; campo++)
            {
                for (int l = 0; l < _niveis.Length; l++)
                {
                    double[] c = _f.Solver.Coeficientes(l, campo);
                    for (int k = 0; k < c.Length; k++) _tmpP[_niveis[l].Inicio + k] = (float)c[k];
                }
                (campo == 0 ? _leste : campo == 1 ? _norte : _inv).CopyFrom(_tmpP);
            }
            var entrada = new float4[_ny];
            for (int j = 0; j < _ny; j++) // cor em XYZ, velocidade em W
            {
                var (r, g, b) = _f.CorantePorAltura?.Invoke((j + 0.5) * _f.H) ?? default;
                entrada[j] = new((float)r, (float)g, (float)b, (float)_f.Entrada(j));
            }
            _entrada.CopyFrom(entrada);
        }
        if (_versaoEstado != _f.VersaoEstado)
        {
            _versaoEstado = _f.VersaoEstado;
            _u.CopyFrom(Simples(_f.U)); _v.CopyFrom(Simples(_f.V));
            EnviarPressao();
            for (int j = 0; j < _ny; j++)
                for (int i = 0; i < _nx; i++)
                {
                    int k = _f.I(i, j);
                    _tmpCor[j * _nx + i] = new((float)_f.Corante[0][k], (float)_f.Corante[1][k], (float)_f.Corante[2][k], (float)_f.Temperatura[k]);
                }
            _cor.CopyFrom(_tmpCor);
        }
        if (_f.TemForca || _forcaNaGpu)
        {
            _fx.CopyFrom(Simples(_f.Fx)); _fy.CopyFrom(Simples(_f.Fy));
            _forcaNaGpu = _f.TemForca;
        }
    }

    private void EnviarPressao()
    {
        double[] p = _f.Solver.P;
        for (int k = 0; k < p.Length; k++) _tmpP[k] = (float)p[k];
        _x.CopyFrom(_tmpP.AsSpan(0, p.Length));
    }

    // ───────────── Passos ─────────────

    /// <summary>O passo é fixo dentro do lote; a folga de 15% cobre o fluido acelerar no meio dele.</summary>
    public const double Folga = 0.85;

    /// <summary>Dá até <paramref name="passos"/> passos sem avançar mais que <paramref name="tempoMax"/>. Devolve o tempo avançado.</summary>
    public double Avancar(int passos, double tempoMax = double.PositiveInfinity)
    {
        double dt = Folga * _f.PassoEstavel();
        if ((double)passos * dt > tempoMax)
        {
            passos = Math.Max(1, (int)Math.Ceiling(tempoMax / dt - 1e-9));
            dt = Math.Min(dt, tempoMax / passos);
        }
        Enviar();
        lock (Trava)
        {
            using var ctx = _gpu.CreateComputeContext();
            for (int p = 0; p < passos; p++) Passo(in ctx, (float)dt);
            ctx.For(_n, new Empacotar(_u, _v, _x, _cor, _pacote, _n, _f.Solver.P.Length, _nx * _ny));
        }
        Receber(passos, dt);
        return passos * dt;
    }

    private void Passo(ref readonly ComputeContext ctx, float dt)
    {
        Contorno(in ctx, _u, _v);
        Estagio(in ctx, _u, _v, _u1b, _v1b, 0, dt);
        Projetar(in ctx, _u1b, _v1b, dt);
        Contorno(in ctx, _u1b, _v1b);
        Estagio(in ctx, _u1b, _v1b, _u2b, _v2b, 0.5f, dt);
        Projetar(in ctx, _u2b, _v2b, 0.5f * dt);
        Contorno(in ctx, _u2b, _v2b);
        ((_u, _v), (_u2b, _v2b)) = ((_u2b, _v2b), (_u, _v));

        ctx.For(_nx, _ny, new Transportar(_u, _v, _cor, _corTmp, _entrada, _geoU, _geoV, _nx, _ny, _s, _lados, dt / (float)_f.H,
            _f.ComCalor ? 1 : 0, (float)(_f.Difusividade / _f.H)));
        ctx.Barrier(_corTmp);
        (_cor, _corTmp) = (_corTmp, _cor);
    }

    private void Contorno(ref readonly ComputeContext ctx, ReadWriteBuffer<float> u, ReadWriteBuffer<float> v)
    {
        ctx.For(_ny + 1, new ContornoLateral(u, v, _entrada, _nx, _ny, _s, _lados));
        ctx.Barrier(u); ctx.Barrier(v);
        ctx.For(_s, new ContornoPisoTeto(u, v, _ny, _s, _f.PisoTetoLiso ? 1 : -1, _f.PisoTetoLiso ? 0 : 2 * (float)_f.VelocidadeTampa));
        ctx.Barrier(u); ctx.Barrier(v);
    }

    private void Estagio(ref readonly ComputeContext ctx, ReadWriteBuffer<float> u, ReadWriteBuffer<float> v,
        ReadWriteBuffer<float> uDest, ReadWriteBuffer<float> vDest, float w, float dt)
    {
        ctx.For(_nx + 1, _ny + 1, new Estagio(u, v, _u, _v, uDest, vDest, _x, _fx, _fy, _cor, _geoU, _geoV, _nx, _ny, _s, _u0, _u1, _periodico,
            (float)_f.H, _f.ComViscosidade ? (float)_f.Viscosidade : 0, _f.ComConveccao ? 1 : 0, _f.ComPressao ? 1 : 0, _f.ComCalor ? 1 : 0, dt, w));
        ctx.Barrier(uDest); ctx.Barrier(vDest);
    }

    private void Projetar(ref readonly ComputeContext ctx, ReadWriteBuffer<float> u, ReadWriteBuffer<float> v, float dt)
    {
        if (!_f.ComPressao) return;
        float e = (float)_f.H / dt;
        ctx.For(_nx, _ny, new Divergencia(u, v, _b, _geoU, _geoV, _nx, _s, _periodico, e));
        ctx.Barrier(_b);
        for (int c = 0; c < Ciclos; c++) CicloV(in ctx);
        ctx.For(_nx + 1, _ny, new Corrigir(u, v, _x, _geoU, _geoV, _nx, _s, _u0, _u1, _periodico, e));
        ctx.Barrier(u); ctx.Barrier(v);
    }

    private void Varrer(ref readonly ComputeContext ctx, int l, int cor)
    {
        var (nx, ny, o) = _niveis[l];
        ctx.For((nx + 1) / 2, ny, new Suavizar(_x, _b, _leste, _norte, _inv, o, nx, cor, _periodico));
        ctx.Barrier(_x);
    }

    private void CicloV(ref readonly ComputeContext ctx)
    {
        int ultimo = _niveis.Length - 1;
        for (int l = 0; l <= ultimo; l++)
        {
            var (nx, ny, o) = _niveis[l];
            if (l == 0) Varrer(in ctx, 0, 0); // o nível fino parte da pressão do passo anterior
            else { ctx.For(nx, ny, new Iniciar(_x, _b, _inv, o, nx)); ctx.Barrier(_x); }
            Varrer(in ctx, l, 1);
            if (l == ultimo) break;
            ctx.For(nx / 2, ny / 2, new Restringir(_x, _b, _leste, _norte, _inv, o, _niveis[l + 1].Inicio, nx, _periodico));
            ctx.Barrier(_b);
        }
        for (int k = 0; k < 8; k++) Varrer(in ctx, ultimo, k & 1);
        for (int l = ultimo - 1; l >= 0; l--)
        {
            var (nx, ny, o) = _niveis[l];
            ctx.For(nx, ny, new Prolongar(_x, _inv, o, _niveis[l + 1].Inicio, nx));
            ctx.Barrier(_x);
            Varrer(in ctx, l, 1); Varrer(in ctx, l, 0);
        }
    }

    // ───────────── GPU → CPU ─────────────

    private void Receber(int passos, double dt)
    {
        double[] p = _f.Solver.P;
        _pacote.CopyTo(_leitura);
        _leitura.Span.CopyTo(_tmpPacote);
        float[] t = _tmpPacote;
        int oP = 2 * _n, oCor = oP + p.Length;
        for (int k = 0; k < p.Length; k++) p[k] = t[oP + k];
        Parallel.For(0, _n / _s, j =>
        {
            for (int k = j * _s; k < (j + 1) * _s; k++) { _f.U[k] = t[k]; _f.V[k] = t[_n + k]; }
            if (j >= _ny) return;
            for (int i = 0, q = oCor + 4 * j * _nx, k = _f.I(0, j); i < _nx; i++, q += 4, k++)
            {
                _f.Corante[0][k] = t[q]; _f.Corante[1][k] = t[q + 1]; _f.Corante[2][k] = t[q + 2]; _f.Temperatura[k] = t[q + 3];
            }
        });
        // Sem saída, a pressão é definida a menos de uma constante, que derivaria até consumir a precisão simples.
        if (_f.Solver.CentrarPressao(_f.Lados != Lateral.EntradaSaida)) EnviarPressao();
        _f.ConcluirLote(passos, dt);

        DivergenciaMaxima = _f.DivergenciaMaxima();
        if (!_f.ComPressao) return;
        if (DivergenciaMaxima > 2 * _f.ToleranciaDivergencia * _ny / 64.0) Ciclos = Math.Min(Ciclos + 1, 8);
        else if (DivergenciaMaxima < 0.5 * _f.ToleranciaDivergencia * _ny / 64.0) Ciclos = Math.Max(Ciclos - 1, 2);
    }

    public void Dispose() { foreach (var r in _recursos) r.Dispose(); }
}
