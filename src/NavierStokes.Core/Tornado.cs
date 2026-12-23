namespace NavierStokes.Core;

/// <summary>
/// Tornado de laboratório: um cilindro de ar girando devagar, com empuxo no centro e chão com atrito, como nos modelos de
/// Fiedler. A força total do empuxo é tal que o ar, sem atrito, subiria com velocidade 1; os ventos saem nessa unidade.
/// Tudo é medido em relação ao chão, que gira junto com o cilindro.
/// </summary>
public sealed class Tornado
{
    public readonly FluidoGirante Fluido;
    public readonly double Rotacao;

    public Tornado(int malha, double rotacao, double reynolds)
    {
        Rotacao = rotacao;
        Fluido = new FluidoGirante(2 * malha, malha, 1) { Viscosidade = 1 / reynolds, Chao = new(true, rotacao), Teto = new(false, 0), Lado = new(false, 0) };
        Fluido.DefinirGiro((r, _) => rotacao * r);
        Fluido.DefinirEmpuxo((r, z) => 1.264 * Math.Exp(-20 * ((z - 0.5) * (z - 0.5) + r * r)));
    }

    /// <summary>Unidade de velocidade em m/s para uma energia disponível (CAPE) em J/kg: √(2·CAPE).</summary>
    public static double EscalaVento(double cape) => Math.Sqrt(2 * cape);

    /// <summary>Categoria na escala Fujita, ou −1 abaixo dela. Vento em km/h.</summary>
    public static int Fujita(double kmh) => kmh < 64 ? -1 : kmh < 117 ? 0 : kmh < 181 ? 1 : kmh < 254 ? 2 : kmh < 333 ? 3 : kmh < 419 ? 4 : 5;

    public RetratoTornado Fotografar()
    {
        var f = Fluido;
        int nr = f.Nr, nz = f.Nz, d = f.I(0, 1) - f.I(0, 0);
        var q = new RetratoTornado(nr, nz, f.H, f.Tempo, new float[nr * nz], new float[nr * nz], new float[nr * nz], new float[nr * nz]);
        double chao = 0;
        for (int j = 0; j < nz; j++)
        {
            double borda = f.P[f.I(nr - 1, j)];
            for (int i = 0; i < nr; i++)
            {
                int k = f.I(i, j), n = j * nr + i;
                double r = (i + 0.5) * f.H, u = 0.5 * (f.U[k] + f.U[k + 1]), v = f.Gama[k] / r - Rotacao * r;
                q.Radial[n] = (float)u; q.Giro[n] = (float)v; q.Vertical[n] = (float)(0.5 * (f.W[k] + f.W[k + d]));
                // Queda de pressão, sem a parte que só equilibra a rotação do cilindro inteiro.
                q.Queda[n] = (float)(borda - f.P[k] - 0.5 * Rotacao * Rotacao * (f.Raio * f.Raio - r * r));
                if ((j + 0.5) * f.H < 0.1) chao = Math.Max(chao, Math.Sqrt(u * u + v * v));
            }
        }
        q.VentoNoChao = chao;
        return q;
    }
}

/// <summary>Campos nos centros das células, índice j·Nr + i, em relação ao chão.</summary>
public sealed record RetratoTornado(int Nr, int Nz, double H, double Tempo, float[] Radial, float[] Giro, float[] Vertical, float[] Queda)
{
    /// <summary>Maior vento horizontal no décimo inferior da altura.</summary>
    public double VentoNoChao { get; set; }

    public double Amostra(float[] c, double r, double z)
    {
        double x = Math.Clamp(r / H - 0.5, 0, Nr - 1.001), y = Math.Clamp(z / H - 0.5, 0, Nz - 1.001);
        int i = (int)x, j = (int)y, k = j * Nr + i;
        x -= i; y -= j;
        return (1 - y) * ((1 - x) * c[k] + x * c[k + 1]) + y * ((1 - x) * c[k + Nr] + x * c[k + Nr + 1]);
    }
}
