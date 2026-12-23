using System.Text;
using NavierStokes.Core;
using NavierStokes.Gpu;

// Confere o simulador contra soluções exatas e resultados publicados. Sai com código 1 se algo falhar.
// As partes são independentes e rodam ao mesmo tempo; cada uma escreve no seu próprio relatório.
Console.OutputEncoding = Encoding.UTF8;
var testes = new List<(string Titulo, Action<Relatorio> Teste)>
{
    ("Taylor-Green 2D: solução exata, decai com exp(−2νπ²t)", TaylorGreen2D),
    ("Cavidade com tampa, Re 100: Ghia, Ghia e Shin (1982)", r => Cavidade(r, 100, 25, -0.21090, -0.24533, 0.17527)),
    ("Cavidade com tampa, Re 1000: Ghia, Ghia e Shin (1982)", r => Cavidade(r, 1000, 45, -0.38289, -0.51550, 0.37095)),
    ("Cilindro, Re 30: esteira estável", r => Cilindro(r, 30)),
    ("Cilindro, Re 150: rua de von Kármán", r => Cilindro(r, 150)),
    ("Bordas: vórtice num cilindro, solução exata", VorticeNoCilindro),
    ("Bordas: cilindro num canal, Schäfer e Turek (1996), Re 20", r => SchaferTurek(r, 64, false)),
    ("Asa: simetria e efeito do ângulo, Re 300", AnguloDaAsa),
    ("Calor: início da convecção, Rayleigh crítico da teoria linear", RayleighCritico),
    ("Calor: Nusselt de Clever e Busse (1974)", r => { Nusselt(r, 5000, 2.116, false); Nusselt(r, 10000, 2.661, false); }),
    ("GPU: Nusselt de Clever e Busse (1974)", r => Nusselt(r, 10000, 2.661, true)),
    ("GPU: cilindro num canal, Schäfer e Turek (1996), Re 20", r => SchaferTurek(r, 128, true)),
    ("GPU: mesma solução que a CPU em todas as cenas", CompararGpu),
    ("GPU: cavidade com tampa, Re 1000", r => Cavidade(r, 1000, 45, -0.38289, -0.51550, 0.37095, true)),
    ("GPU: cilindro, Re 150", r => Cilindro(r, 150, true)),
    ("3D: fluxo ABC, solução exata que decai com exp(−νt)", FluxoAbc),
    ("3D: Taylor-Green sem viscosidade", TaylorGreenEuler),
    ("3D: Taylor-Green, balanço de energia em Re 100", r => TaylorGreen3D(r, 100)),
    ("3D: Taylor-Green, balanço de energia em Re 400", r => TaylorGreen3D(r, 400)),
    ("3D: velocidade de um anel de vórtice, fórmula de Saffman", AnelDeVortice),
    ("3D: balanço de energia dos vórtices que colidem", VorticesQueColidem),
    ("Tornado: cilindro com tampa giratória, Bhaumik e Lakshmisha (2007)", TampaGiratoria),
    ("Tornado: efeito da rotação", RotacaoDoTornado),
};
// Opcional: passe um trecho do título para rodar só essas partes. Ex.: "3D" ou "Cilindro".
string filtro = args.Length > 0 ? args[0] : "";
var partes = testes.Where(t => t.Titulo.Contains(filtro, StringComparison.OrdinalIgnoreCase)).Select(t => Rodar(t.Titulo, t.Teste)).ToList();
if (partes.Count == 0) { Console.WriteLine($"Nenhuma parte contém \"{filtro}\"."); return 1; }
bool tudoOk = true;
foreach (var p in partes)
{
    var r = await p;
    Console.Write(r.Texto);
    tudoOk &= r.Ok;
}
Console.WriteLine(tudoOk ? "\nTudo conferiu." : "\nHouve falhas.");
return tudoOk ? 0 : 1;

static Task<Relatorio> Rodar(string titulo, Action<Relatorio> teste) => Task.Factory.StartNew(() =>
{
    var r = new Relatorio();
    r.Texto.AppendLine(titulo);
    teste(r);
    return r;
}, TaskCreationOptions.LongRunning);

static void TaylorGreen2D(Relatorio r)
{
    double erroAnt = 0, ordem = 0;
    foreach (int n in new[] { 16, 32, 64 })
    {
        var f = new Fluido2D(n, n, 1, Lateral.ParedeLisa, true) { Viscosidade = 0.01, ToleranciaDivergencia = 1e-8 };
        double Ue(double x, double y) => Math.Sin(Math.PI * x) * Math.Cos(Math.PI * y);
        f.DefinirVelocidade(Ue, (x, y) => -Ue(y, x));
        while (f.Tempo < 1 - 1e-12) f.Passo(1 - f.Tempo);
        double q = Math.Exp(-2 * 0.01 * Math.PI * Math.PI), soma = 0;
        for (int j = 0; j < n; j++)
            for (int i = 1; i < n; i++) soma += Math.Pow(f.U[f.I(i, j)] - q * Ue(i * f.H, (j + 0.5) * f.H), 2);
        double erro = Math.Sqrt(soma / (n * n));
        if (erroAnt > 0) ordem = Math.Log2(erroAnt / erro);
        r.Nota($"malha {n,3}: erro {erro:0.00e+0}, ordem {ordem:0.00}");
        erroAnt = erro;
    }
    r.Conferir("erro na malha 64", erroAnt, 0, 1e-4);
    r.Conferir("ordem de convergência ≥ 2", Math.Min(ordem, 2), 2, 0.3);
}

static void Cavidade(Relatorio r, double re, double tempo, double uMin, double vMin, double vMax, bool gpu = false)
{
    if (gpu && SemGpu(r)) return;
    var f = Cena.Todas[3].Criar(96);
    f.Viscosidade = 1 / re;
    using var placa = gpu ? new AceleradorGpu(f) : null;
    while (f.Tempo < tempo) if (placa is null) f.Passo(); else placa.Avancar(20);
    double a = 0, b = 0, c = 0;
    for (int k = 1; k < 400; k++)
    {
        a = Math.Min(a, f.VelocidadeEm(0.5, k / 400.0).U);
        double v = f.VelocidadeEm(k / 400.0, 0.5).V;
        b = Math.Min(b, v); c = Math.Max(c, v);
    }
    r.Conferir("menor u em x = 0,5", a, uMin, 0.015);
    r.Conferir("menor v em y = 0,5", b, vMin, 0.015);
    r.Conferir("maior v em y = 0,5", c, vMax, 0.015);
}

static void Cilindro(Relatorio r, double re, bool gpu = false)
{
    if (gpu && SemGpu(r)) return;
    var cena = Cena.Todas[0];
    var f = cena.Criar(96);
    f.Viscosidade = cena.ViscosidadePara(re);
    using var placa = gpu ? new AceleradorGpu(f) : null;
    var freq = new Frequencimetro();
    double clMin = 0, clMax = 0, cd = 0, q = 0.5 * Cena.DiametroCilindro; int n = 0;
    while (f.Tempo < 20)
    {
        if (placa is null) f.Passo(); else placa.Avancar(6);
        var (fx, fy) = f.ForcaNosSolidos();
        freq.Amostra(f.Tempo, fy / q);
        if (f.Tempo < 15) continue;
        clMin = Math.Min(clMin, fy / q); clMax = Math.Max(clMax, fy / q); cd += fx / q; n++;
    }
    double amp = (clMax - clMin) / 2, div = 0;
    for (int j = 0; j < f.Ny; j++) for (int i = 0; i < f.Nx; i++) div = Math.Max(div, Math.Abs(f.Divergencia(i, j)));
    r.Nota($"Cd médio {cd / n:0.00}, |div u| máximo {div:0.0e+0}");
    r.Conferir("divergência residual", div, 0, 5e-3);
    if (re < 47) { r.Conferir("amplitude da sustentação", amp, 0, 0.02); return; }
    r.Conferir("amplitude da sustentação", amp, 0.65, 0.35);
    // Sem confinamento, St ≈ 0,18; as paredes (15% de bloqueio) aceleram o fluxo e aumentam o valor.
    r.Conferir("número de Strouhal", (freq.Frequencia ?? 0) * Cena.DiametroCilindro, 0.20, 0.03);
}

/// Fluido girando dentro de um cilindro parado: u = J1(λr/R), λ = primeiro zero de J1, decai com exp(−νλ²t/R²).
/// O centro fica fora dos nós para que a parede corte as células em todas as posições possíveis.
static void VorticeNoCilindro(Relatorio r)
{
    const double lambda = 3.8317059702, raio = 0.4, nu = 0.002, cx = 0.503, cy = 0.507;
    static double J1(double x)
    {
        double s = 0;
        for (int k = 0; k < 200; k++) { double t = Math.PI * (k + 0.5) / 200; s += Math.Cos(t - x * Math.Sin(t)); }
        return s / 200;
    }
    static double Dist(double x, double y) => Math.Sqrt(Math.Pow(x - cx, 2) + Math.Pow(y - cy, 2));
    static double Giro(double x, double y) { double d = Dist(x, y); return d < raio && d > 1e-9 ? J1(lambda * d / raio) / d : 0; }
    double anterior = 0, ordem = 0;
    foreach (int n in new[] { 32, 64, 128 })
    {
        var f = new Fluido2D(n, n, 1, Lateral.Parede, false) { Viscosidade = nu, ToleranciaDivergencia = 1e-5 };
        f.DefinirSolidos((x, y) => raio - Dist(x, y));
        f.DefinirVelocidade((x, y) => -(y - cy) * Giro(x, y), (x, y) => (x - cx) * Giro(x, y));
        while (f.Tempo < 2 - 1e-9) f.Passo(2 - f.Tempo);
        double q = Math.Exp(-nu * lambda * lambda / (raio * raio) * 2), soma = 0;
        for (int j = 0; j < n; j++)
            for (int i = 1; i < n; i++)
            {
                double x = i * f.H, y = (j + 0.5) * f.H;
                soma += Math.Pow(f.U[f.I(i, j)] + q * (y - cy) * Giro(x, y), 2);
            }
        double erro = Math.Sqrt(soma) / n;
        if (anterior > 0) ordem = Math.Log2(anterior / erro);
        r.Nota($"malha {n,3}: erro {erro:0.00e+0}, ordem {ordem:0.00}");
        anterior = erro;
    }
    r.Conferir("erro na malha 128", anterior, 0, 2e-4);
    r.Conferir("ordem de convergência ~ 2", Math.Min(ordem, 2), 2, 0.4);
}

/// A asa é simétrica e está no meio do túnel: sem ângulo não há sustentação, e ângulos opostos dão forças opostas.
static void AnguloDaAsa(Relatorio r)
{
    var cena = Cena.Todas.First(c => c.ComAngulo);
    var f = cena.Criar(96);
    f.Viscosidade = cena.ViscosidadePara(300);
    (double Cl, double Cd) Medir(double angulo)
    {
        f.MudarSolidos(Cena.Asa(angulo));
        double fim = f.Tempo + 5;
        while (f.Tempo < fim) f.Passo();
        var (fx, fy) = f.ForcaNosSolidos();
        return (fy / (0.5 * cena.Comprimento), fx / (0.5 * cena.Comprimento));
    }
    var zero = Medir(0); var sobe = Medir(8); var desce = Medir(-8);
    r.Nota($"Cl a 0°, 8° e −8°: {zero.Cl:0.0000}, {sobe.Cl:0.0000}, {desce.Cl:0.0000}; Cd: {zero.Cd:0.000}, {sobe.Cd:0.000}, {desce.Cd:0.000}");
    r.Conferir("sustentação a 0°", zero.Cl, 0, 5e-3);
    r.Conferir("sustentações opostas se anulam", sobe.Cl + desce.Cl, 0, 1e-2);
    r.Conferir("a asa a 8° empurra para cima", Math.Sign(sobe.Cl - 0.1), 1, 0);
    r.Conferir("mesmo arrasto a 8° e −8°", sobe.Cd - desce.Cd, 0, 5e-3);
}

static Fluido2D PlacasAquecidas(int ny, double ra, double amplitude)
{
    // Largura de um par de rolos com o comprimento de onda mais instável, ~2 alturas.
    var f = new Fluido2D(2 * ny, ny, 1, Lateral.Periodica, false) { ComCalor = true, Prandtl = 0.71, Viscosidade = Math.Sqrt(0.71 / ra), ToleranciaDivergencia = 1e-4 };
    f.DefinirTemperatura((x, y) => 1 - y + amplitude * Math.Sin(Math.PI * y) * Math.Cos(Math.PI * x));
    return f;
}

/// Uma perturbação minúscula morre abaixo do Rayleigh crítico e cresce acima. O zero da taxa de crescimento é o valor crítico.
static void RayleighCritico(Relatorio r)
{
    static double Taxa(double ra)
    {
        var f = PlacasAquecidas(32, ra, 0.002);
        while (f.Tempo < 25) f.Passo();
        double t = f.Tempo, e = f.Integrais().Energia;
        while (f.Tempo < 45) f.Passo();
        return 0.5 * Math.Log(f.Integrais().Energia / e) / (f.Tempo - t);
    }
    double a = Taxa(1650), b = Taxa(1760);
    r.Nota($"taxa de crescimento {a:0.0000} em Ra 1650 e {b:0.0000} em Ra 1760");
    r.Conferir("Rayleigh crítico", 1650 - 110 * a / (b - a), 1707.76, 15);
}

static void Nusselt(Relatorio r, double ra, double esperado, bool gpu)
{
    if (gpu && SemGpu(r)) return;
    var f = PlacasAquecidas(gpu ? 64 : 32, ra, 0.1);
    using var placa = gpu ? new AceleradorGpu(f) : null;
    while (f.Tempo < 50) if (placa is null) f.Passo(); else placa.Avancar(40);
    r.Conferir($"Nusselt, Ra {ra:0}", f.Nusselt(), esperado, 0.02);
}

static void SchaferTurek(Relatorio r, int ny, bool gpu)
{
    if (gpu && SemGpu(r)) return;
    const double alt = 0.41, uMax = 0.3, d = 0.1;
    static double Perfil(double y) => 4 * uMax * y * (alt - y) / (alt * alt);
    var f = new Fluido2D(ny * 11 / 2, ny, alt, Lateral.EntradaSaida, false) { Viscosidade = 1e-3, PerfilEntrada = Perfil };
    f.DefinirSolidos((x, y) => Math.Sqrt(Math.Pow(x - 0.2, 2) + Math.Pow(y - 0.2, 2)) - d / 2);
    f.DefinirVelocidade((_, y) => Perfil(y), (_, _) => 0);
    using var placa = gpu ? new AceleradorGpu(f) : null;
    while (f.Tempo < 12) if (placa is null) f.Passo(); else placa.Avancar(40);
    var (fx, fy) = f.ForcaNosSolidos();
    double escala = 2 / (0.2 * 0.2 * d); // velocidade média 0,2
    r.Nota($"{d / f.H:0} células no diâmetro");
    r.Conferir("coeficiente de arrasto", fx * escala, 5.5795, 0.03);
    r.Conferir("coeficiente de sustentação", fy * escala, 0.0106, gpu ? 0.005 : 0.03);
}

static bool SemGpu(Relatorio r)
{
    if (AceleradorGpu.PlacaDisponivel() is { } nome) { r.Nota(nome); return false; }
    r.Nota("PULADO: nenhuma placa de vídeo compatível.");
    return true;
}

static void CompararGpu(Relatorio r)
{
    if (SemGpu(r)) return;
    foreach (var cena in Cena.Todas)
    {
        Fluido2D a = cena.Criar(64), b = cena.Criar(64);
        a.Viscosidade = b.Viscosidade = cena.ViscosidadePara(cena.ReInicial);
        using var placa = new AceleradorGpu(b);
        // Um obstáculo e um pingo de corante no meio do caminho exercitam o reenvio de estado para a GPU.
        for (int etapa = 1; etapa <= 2; etapa++)
        {
            double fim = 0.25 * etapa;
            while (a.Tempo < fim - 1e-9) a.Passo(fim - a.Tempo);
            while (b.Tempo < fim - 1e-9) placa.Avancar(6, fim - b.Tempo);
            if (etapa == 1) foreach (var f in new[] { a, b }) { f.Pincel(0.8, 0.75, 0.06, true); f.Pingar(0.5, 0.2, 0.05, 1, 1, 1); }
        }
        double soma = 0;
        for (int j = 0; j < a.Ny; j++)
            for (int i = 0; i < a.Nx; i++)
            {
                int k = a.I(i, j);
                soma += Math.Pow(a.U[k] - b.U[k], 2) + Math.Pow(a.V[k] - b.V[k], 2) + Math.Pow(a.Temperatura[k] - b.Temperatura[k], 2);
            }
        r.Conferir($"{cena.Nome}: diferença média", Math.Sqrt(soma / (a.Nx * a.Ny)), 0, 1e-3);
    }
}

static void FluxoAbc(Relatorio r)
{
    var f = new Fluido3D(32, 0.1);
    f.Definir((x, y, z) => (Math.Sin(z) + Math.Cos(y), Math.Sin(x) + Math.Cos(z), Math.Sin(y) + Math.Cos(x)));
    double e0 = f.Energia;
    while (f.Tempo < 2 - 1e-12) f.Passo(2 - f.Tempo);
    r.Conferir("energia em t = 2", f.Energia / e0, Math.Exp(-0.4), 1e-6);
}

static void TaylorGreenEuler(Relatorio r)
{
    var f = Fluido3D.TaylorGreen(64, 0);
    r.Conferir("energia inicial", f.Energia, 0.125, 1e-12);
    r.Conferir("enstrofia inicial", f.Enstrofia, 0.375, 1e-12);
    r.Conferir("vorticidade máxima inicial", f.VorticidadeMaxima, 2, 1e-6);
    while (f.Tempo < 3) f.Passo();
    r.Conferir("energia conservada em t = 3", f.Energia, 0.125, 1e-5);
}

static void TaylorGreen3D(Relatorio r, double re)
{
    var f = Fluido3D.TaylorGreen(64, 1 / re);
    double e0 = f.Energia, dissipada = 0, wMax = 0; double? perdeu = null;
    while (f.Tempo < 10)
    {
        double t = f.Tempo, z = f.Enstrofia;
        f.Passo();
        dissipada += (f.Tempo - t) * (z + f.Enstrofia) / re;
        wMax = Math.Max(wMax, f.VorticidadeMaxima);
        if (!f.Resolvido) perdeu ??= f.Tempo;
    }
    r.Nota($"|ω| máxima {wMax:0.0}; malha 64³ insuficiente a partir de t = {perdeu?.ToString("0.0") ?? "nunca"}");
    r.Conferir("energia perdida = 2ν∫enstrofia", e0 - f.Energia, dissipada, 2e-4);
}

/// Um anel fino anda sozinho com U = Γ/(4πR)·[ln(8R/a) − 0,558], a = √2·(desvio-padrão do núcleo) (Saffman, 1970).
/// No cubo periódico sem vazão média, as cópias do anel o freiam em (2/3)·πR²Γ/(2π)³.
/// O anel não nasce em equilíbrio: até t ≈ 2 ele se acomoda e abre um pouco, depois oscila de leve. Por isso a fórmula usa
/// o raio medido, e a velocidade é a média de t = 2 a 6.
static void AnelDeVortice(Relatorio r)
{
    const double Gama = 1, R = 1, Nucleo = 0.12, Nu = 2e-4;
    var f = new Fluido3D(64, Nu);
    f.DefinirFilamentos(Gama, Nucleo, s => (Math.PI + R * Math.Cos(2 * Math.PI * s), Math.PI + R * Math.Sin(2 * Math.PI * s), Math.PI - 0.5));
    // Altura e raio médios do anel, ponderados por ω². O campo |ω| é do início do último passo.
    (double T, double Z, double Raio) Medida()
    {
        double t = f.Tempo, h = 2 * Math.PI / f.N, soma = 0, z = 0, raio = 0;
        f.Passo();
        for (int k = 0, q = 0; k < f.N; k++)
            for (int j = 0; j < f.N; j++)
                for (int i = 0; i < f.N; i++, q++)
                {
                    double w2 = Math.Pow(f.ModuloVorticidade[q], 2), x = i * h - Math.PI, y = j * h - Math.PI;
                    soma += w2; z += w2 * k * h; raio += w2 * Math.Sqrt(x * x + y * y);
                }
        return (t, z / soma, raio / soma);
    }
    while (f.Tempo < 2) f.Passo(2 - f.Tempo);
    var a = Medida();
    while (f.Tempo < 6) f.Passo(6 - f.Tempo);
    var b = Medida();
    double raio = (a.Raio + b.Raio) / 2;
    double nucleo = Math.Sqrt(2 * (Nucleo * Nucleo + 2 * Nu * (a.T + b.T) / 2));
    double teoria = Gama / (4 * Math.PI * raio) * (Math.Log(8 * raio / nucleo) - 0.558) - 2.0 / 3 * Math.PI * raio * raio * Gama / Math.Pow(2 * Math.PI, 3);
    r.Conferir("velocidade do anel", (b.Z - a.Z) / (b.T - a.T), teoria, 0.03 * teoria);
}

static void VorticesQueColidem(Relatorio r)
{
    foreach (var c in Condicao3D.Todas.Skip(1))
    {
        var f = c.Criar(32, 100);
        double e0 = f.Energia, dissipada = 0;
        while (f.Tempo < c.TempoFinal)
        {
            double t = f.Tempo, z = f.Enstrofia;
            f.Passo();
            dissipada += (f.Tempo - t) * (z + f.Enstrofia) * f.Viscosidade;
        }
        r.Conferir($"{c.Nome}: energia perdida / inicial", (e0 - f.Energia) / e0, dissipada / e0, 5e-3);
    }
}

/// Cilindro fechado, tampa de cima girando: o fluido desce pelo lado e sobe pelo eixo. Acima de um certo Reynolds surge no eixo
/// uma bolha em que ele desce. Referência lida da figura 8 de arXiv:1806.10241, com precisão de uns 2%.
static void TampaGiratoria(Relatorio r)
{
    static (double Pico, double Onde, double Minimo) Eixo(double re, double tempo)
    {
        var f = new FluidoGirante(60, 90, 1.5) { Viscosidade = 1 / re, Teto = new(true, 1), Chao = new(true, 0), Lado = new(true, 0) };
        while (f.Tempo < tempo) f.Passo(); // antes de t = 200 o escoamento ainda se acomoda
        var w = Enumerable.Range(0, f.Nz + 1).Select(f.NoEixo).ToArray();
        return (w.Max(), (double)Array.IndexOf(w, w.Max()) / f.Nz, w.Skip(5).SkipLast(5).Min());
    }
    var tb = Task.Run(() => Eixo(1290, 300));
    var a = Eixo(990, 200);
    var b = tb.Result;
    r.Conferir("Re 990: maior velocidade no eixo", a.Pico, 0.099, 0.004);
    r.Conferir("Re 990: altura desse ponto", a.Onde, 0.20, 0.02);
    r.Conferir("Re 990: sem bolha (0 = sim)", a.Minimo > 0 ? 0 : 1, 0, 0);
    r.Conferir("Re 1290: descida na bolha", b.Minimo, -0.005, 0.002);
}

/// Sem rotação não há giro; com rotação média o vento no chão, depois de formado, supera o de rotação alta.
static void RotacaoDoTornado(Relatorio r)
{
    static double Vento(double rotacao, double de, double ate)
    {
        var t = new Tornado(48, rotacao, 3000);
        while (t.Fluido.Tempo < de) t.Fluido.Passo();
        double soma = 0; int n = 0;
        while (t.Fluido.Tempo < ate) { t.Fluido.Passo(); if (n++ % 10 == 0) soma += t.Fotografar().VentoNoChao; }
        return soma / ((n + 9) / 10);
    }
    double nada = Vento(0, 25, 40), media = Vento(0.1, 25, 40), alta = Vento(0.4, 25, 40);
    r.Nota($"vento médio no chão: {nada:0.00} sem rotação, {media:0.00} com 0,1 e {alta:0.00} com 0,4");
    r.Conferir("rotação média tem o vento mais forte (0 = sim)", media > 1.1 * alta && alta > 1.5 * nada ? 0 : 1, 0, 0);
}

sealed class Relatorio
{
    public StringBuilder Texto { get; } = new();
    public bool Ok { get; private set; } = true;
    public void Nota(string s) => Texto.AppendLine($"        {s}");
    public void Conferir(string nome, double obtido, double esperado, double tolerancia)
    {
        bool ok = Math.Abs(obtido - esperado) <= tolerancia;
        Ok &= ok;
        Texto.AppendLine($"  {(ok ? "ok   " : "FALHA")} {nome,-34} obtido {obtido,9:0.00000}  esperado {esperado,9:0.00000}  tolerância {tolerancia:0.0e+0}");
    }
}
