using ComputeSharp;

namespace NavierStokes.Gpu;

// Cada shader é a versão em GPU de um laço de Fluido2D ou SolverPressao; a matemática é a mesma, em precisão simples.
// Velocidades usam a malha com 2 células fantasmas: k = (j + 2)·s + i + 2.
// Pressão usa 1 célula fantasma: q = o + (j + 1)·(nx + 2) + i + 1, com todos os níveis do multigrid no mesmo buffer.

internal static class Esquema
{
    /// <summary>Valor na face reconstruído a montante com limitador de Koren.</summary>
    public static float Face(float vel, float mm, float m, float p, float pp) =>
        vel >= 0 ? Montante(mm, m, p) : Montante(pp, p, m);

    private static float Montante(float uu, float c, float d)
    {
        float a = c - uu, b = d - c;
        if (a * b <= 0) return c;
        float r = a / b;
        return c + 0.5f * Hlsl.Min(2 * r, Hlsl.Min((1 + 2 * r) / 3, 2)) * b;
    }

    public static float3 Face3(float vel, float3 mm, float3 m, float3 p, float3 pp) =>
        vel >= 0 ? Montante3(mm, m, p) : Montante3(pp, p, m);

    private static float3 Montante3(float3 uu, float3 c, float3 d) =>
        new(Montante(uu.X, c.X, d.X), Montante(uu.Y, c.Y, d.Y), Montante(uu.Z, c.Z, d.Z));
}

/// <summary>Contornos laterais. lados: 0 parede, 1 parede lisa, 2 entrada/saída, 3 periódica.</summary>
[ThreadGroupSize(DefaultThreadGroupSizes.X)]
[GeneratedComputeShaderDescriptor]
internal readonly partial struct ContornoLateral(
    ReadWriteBuffer<float> u, ReadWriteBuffer<float> v, ReadOnlyBuffer<int> solido, int nx, int s, int lados, float entrada) : IComputeShader
{
    public void Execute()
    {
        int e = (ThreadIds.X + 2) * s + 2, d = e + nx;
        if (lados == 3)
        {
            u[d] = u[e]; u[d + 1] = u[e + 1]; u[d + 2] = u[e + 2]; u[e - 1] = u[d - 1]; u[e - 2] = u[d - 2];
            v[d] = v[e]; v[d + 1] = v[e + 1]; v[e - 1] = v[d - 1]; v[e - 2] = v[d - 2];
        }
        else if (lados == 2)
        {
            float ue = solido[e] != 0 ? 0 : entrada;
            u[e] = ue; u[e - 1] = ue; u[e - 2] = ue; u[d + 1] = u[d]; u[d + 2] = u[d];
            v[e - 1] = -v[e]; v[e - 2] = -v[e + 1]; v[d] = v[d - 1]; v[d + 1] = v[d - 1];
        }
        else
        {
            float q = lados == 1 ? 1 : -1;
            u[e] = 0; u[d] = 0;
            u[e - 1] = -u[e + 1]; u[e - 2] = -u[e + 2]; u[d + 1] = -u[d - 1]; u[d + 2] = -u[d - 2];
            v[e - 1] = q * v[e]; v[e - 2] = q * v[e + 1]; v[d] = q * v[d - 1]; v[d + 1] = q * v[d - 2];
        }
    }
}

[ThreadGroupSize(DefaultThreadGroupSizes.X)]
[GeneratedComputeShaderDescriptor]
internal readonly partial struct ContornoPisoTeto(
    ReadWriteBuffer<float> u, ReadWriteBuffer<float> v, int ny, int s, float espelho, float tampa2) : IComputeShader
{
    public void Execute()
    {
        int b = 2 * s + ThreadIds.X, t = b + ny * s;
        v[b] = 0; v[t] = 0;
        v[b - s] = -v[b + s]; v[b - 2 * s] = -v[b + 2 * s]; v[t + s] = -v[t - s]; v[t + 2 * s] = -v[t - 2 * s];
        u[b - s] = espelho * u[b]; u[b - 2 * s] = espelho * u[b + s];
        u[t] = tampa2 + espelho * u[t - s]; u[t + s] = tampa2 + espelho * u[t - 2 * s];
    }
}

/// <summary>Convecção, difusão e força, e a combinação do estágio: destino = w·inicial + (1 − w)·(u + dt·L(u)).</summary>
[ThreadGroupSize(DefaultThreadGroupSizes.XY)]
[GeneratedComputeShaderDescriptor]
internal readonly partial struct Estagio(
    ReadWriteBuffer<float> u, ReadWriteBuffer<float> v, ReadWriteBuffer<float> uIni, ReadWriteBuffer<float> vIni,
    ReadWriteBuffer<float> uDest, ReadWriteBuffer<float> vDest, ReadOnlyBuffer<float> fx, ReadOnlyBuffer<float> fy,
    ReadOnlyBuffer<int> tipoU, ReadOnlyBuffer<int> tipoV,
    int nx, int ny, int s, int u0, int u1, float h, float nu, float conv, float dt, float w) : IComputeShader
{
    public void Execute()
    {
        int i = ThreadIds.X, j = ThreadIds.Y, k = (j + 2) * s + i + 2;
        float a, d;
        if (j < ny && i >= u0 && i <= u1 && tipoU[k] == 0)
        {
            float ue = 0.5f * (u[k] + u[k + 1]), uo = 0.5f * (u[k - 1] + u[k]);
            float vn = 0.5f * (v[k - 1 + s] + v[k + s]), vs = 0.5f * (v[k - 1] + v[k]);
            a = (ue * Esquema.Face(ue, u[k - 1], u[k], u[k + 1], u[k + 2]) - uo * Esquema.Face(uo, u[k - 2], u[k - 1], u[k], u[k + 1])
               + vn * Esquema.Face(vn, u[k - s], u[k], u[k + s], u[k + 2 * s]) - vs * Esquema.Face(vs, u[k - 2 * s], u[k - s], u[k], u[k + s])) / h;
            float n = tipoU[k + s] == 2 ? -u[k] : u[k + s], b = tipoU[k - s] == 2 ? -u[k] : u[k - s];
            d = nu / (h * h) * (u[k + 1] + u[k - 1] + n + b - 4 * u[k]);
            uDest[k] = w * uIni[k] + (1 - w) * (u[k] + dt * (d - conv * a + fx[k]));
        }
        else uDest[k] = u[k];

        if (j > 0 && j < ny && i < nx && tipoV[k] == 0)
        {
            float vn = 0.5f * (v[k] + v[k + s]), vs = 0.5f * (v[k - s] + v[k]);
            float ue = 0.5f * (u[k + 1 - s] + u[k + 1]), uo = 0.5f * (u[k - s] + u[k]);
            a = (vn * Esquema.Face(vn, v[k - s], v[k], v[k + s], v[k + 2 * s]) - vs * Esquema.Face(vs, v[k - 2 * s], v[k - s], v[k], v[k + s])
               + ue * Esquema.Face(ue, v[k - 1], v[k], v[k + 1], v[k + 2]) - uo * Esquema.Face(uo, v[k - 2], v[k - 1], v[k], v[k + 1])) / h;
            float l = tipoV[k + 1] == 2 ? -v[k] : v[k + 1], o = tipoV[k - 1] == 2 ? -v[k] : v[k - 1];
            d = nu / (h * h) * (v[k + s] + v[k - s] + l + o - 4 * v[k]);
            vDest[k] = w * vIni[k] + (1 - w) * (v[k] + dt * (d - conv * a + fy[k]));
        }
        else vDest[k] = v[k];
    }
}

/// <summary>Lado direito da equação da pressão.</summary>
[ThreadGroupSize(DefaultThreadGroupSizes.XY)]
[GeneratedComputeShaderDescriptor]
internal readonly partial struct Divergencia(
    ReadWriteBuffer<float> u, ReadWriteBuffer<float> v, ReadWriteBuffer<float> b, ReadOnlyBuffer<int> solido,
    int nx, int s, int periodico, float e) : IComputeShader
{
    public void Execute()
    {
        int i = ThreadIds.X, j = ThreadIds.Y, k = (j + 2) * s + i + 2;
        int leste = periodico != 0 && i == nx - 1 ? k - i : k + 1;
        b[(j + 1) * (nx + 2) + i + 1] = solido[k] != 0 ? 0 : -e * (u[leste] - u[k] + v[k + s] - v[k]);
    }
}

/// <summary>Meia varredura de Gauss-Seidel vermelho-preto em um nível do multigrid.</summary>
[ThreadGroupSize(DefaultThreadGroupSizes.XY)]
[GeneratedComputeShaderDescriptor]
internal readonly partial struct Suavizar(
    ReadWriteBuffer<float> x, ReadWriteBuffer<float> b, ReadOnlyBuffer<float> leste, ReadOnlyBuffer<float> norte, ReadOnlyBuffer<float> inv,
    int o, int nx, int cor, int periodico) : IComputeShader
{
    public void Execute()
    {
        int j = ThreadIds.Y, i = 2 * ThreadIds.X + ((j + cor) & 1), s = nx + 2;
        if (i >= nx) return;
        int q = o + (j + 1) * s + i + 1;
        int l = periodico != 0 && i == nx - 1 ? q - nx + 1 : q + 1, w = periodico != 0 && i == 0 ? q + nx - 1 : q - 1;
        x[q] = (b[q] + leste[q] * x[l] + leste[q - 1] * x[w] + norte[q] * x[q + s] + norte[q - s] * x[q - s]) * inv[q];
    }
}

/// <summary>Primeira meia varredura partindo de x = 0: dispensa limpar o nível antes.</summary>
[ThreadGroupSize(DefaultThreadGroupSizes.XY)]
[GeneratedComputeShaderDescriptor]
internal readonly partial struct Iniciar(
    ReadWriteBuffer<float> x, ReadWriteBuffer<float> b, ReadOnlyBuffer<float> inv, int o, int nx) : IComputeShader
{
    public void Execute()
    {
        int q = o + (ThreadIds.Y + 1) * (nx + 2) + ThreadIds.X + 1;
        x[q] = ((ThreadIds.X + ThreadIds.Y) & 1) == 0 ? b[q] * inv[q] : 0;
    }
}

/// <summary>Soma o resíduo de 2×2 células finas (nível em of) numa célula grossa (nível em oc).</summary>
[ThreadGroupSize(DefaultThreadGroupSizes.XY)]
[GeneratedComputeShaderDescriptor]
internal readonly partial struct Restringir(
    ReadWriteBuffer<float> x, ReadWriteBuffer<float> b, ReadOnlyBuffer<float> leste, ReadOnlyBuffer<float> norte, ReadOnlyBuffer<float> inv,
    int of, int oc, int nxFino, int periodico) : IComputeShader
{
    private float Residuo(int i, int j)
    {
        int s = nxFino + 2, q = of + (j + 1) * s + i + 1;
        if (inv[q] == 0) return 0;
        int l = periodico != 0 && i == nxFino - 1 ? q - nxFino + 1 : q + 1, w = periodico != 0 && i == 0 ? q + nxFino - 1 : q - 1;
        return b[q] - leste[q] * (x[q] - x[l]) - leste[q - 1] * (x[q] - x[w]) - norte[q] * (x[q] - x[q + s]) - norte[q - s] * (x[q] - x[q - s]);
    }

    public void Execute()
    {
        int i = 2 * ThreadIds.X, j = 2 * ThreadIds.Y;
        b[oc + (ThreadIds.Y + 1) * (nxFino / 2 + 2) + ThreadIds.X + 1] = Residuo(i, j) + Residuo(i + 1, j) + Residuo(i, j + 1) + Residuo(i + 1, j + 1);
    }
}

[ThreadGroupSize(DefaultThreadGroupSizes.XY)]
[GeneratedComputeShaderDescriptor]
internal readonly partial struct Prolongar(ReadWriteBuffer<float> x, ReadOnlyBuffer<float> inv, int of, int oc, int nxFino) : IComputeShader
{
    public void Execute()
    {
        int q = of + (ThreadIds.Y + 1) * (nxFino + 2) + ThreadIds.X + 1;
        if (inv[q] != 0) x[q] += x[oc + (ThreadIds.Y / 2 + 1) * (nxFino / 2 + 2) + ThreadIds.X / 2 + 1];
    }
}

/// <summary>Subtrai o gradiente da pressão.</summary>
[ThreadGroupSize(DefaultThreadGroupSizes.XY)]
[GeneratedComputeShaderDescriptor]
internal readonly partial struct Corrigir(
    ReadWriteBuffer<float> u, ReadWriteBuffer<float> v, ReadWriteBuffer<float> p, ReadOnlyBuffer<int> tipoU, ReadOnlyBuffer<int> tipoV,
    int nx, int s, int u0, int u1, int periodico, float e) : IComputeShader
{
    public void Execute()
    {
        int i = ThreadIds.X, j = ThreadIds.Y, k = (j + 2) * s + i + 2, q = (j + 1) * (nx + 2) + i + 1;
        int w = periodico != 0 && i == 0 ? q + nx - 1 : q - 1;
        if (i >= u0 && i <= u1 && tipoU[k] == 0) u[k] -= (p[q] - p[w]) / e;
        if (j > 0 && i < nx && tipoV[k] == 0) v[k] -= (p[q] - p[q - nx - 2]) / e;
    }
}

/// <summary>Transporte do corante (3 canais). Sem células fantasmas: os índices são dobrados ou grampeados nas bordas.</summary>
[ThreadGroupSize(DefaultThreadGroupSizes.XY)]
[GeneratedComputeShaderDescriptor]
internal readonly partial struct Transportar(
    ReadWriteBuffer<float> u, ReadWriteBuffer<float> v, ReadWriteBuffer<float4> c, ReadWriteBuffer<float4> destino,
    ReadOnlyBuffer<float4> entrada, ReadOnlyBuffer<int> solido, int nx, int ny, int s, int lados, float a) : IComputeShader
{
    private float3 Cor(int i, int j)
    {
        j = Hlsl.Clamp(j, 0, ny - 1);
        if (lados == 3) i = (i + nx) % nx;
        else if (lados == 2 && i < 0) return entrada[j].XYZ;
        else i = Hlsl.Clamp(i, 0, nx - 1);
        return c[j * nx + i].XYZ;
    }

    public void Execute()
    {
        int i = ThreadIds.X, j = ThreadIds.Y, k = (j + 2) * s + i + 2;
        float4 saida = default;
        if (solido[k] == 0)
        {
            float uo = u[k], ue = u[k + 1], vs = v[k], vn = v[k + s];
            float3 m = Cor(i, j), o1 = Cor(i - 1, j), l1 = Cor(i + 1, j), b1 = Cor(i, j - 1), t1 = Cor(i, j + 1);
            float3 fluxo = ue * Esquema.Face3(ue, o1, m, l1, Cor(i + 2, j)) - uo * Esquema.Face3(uo, Cor(i - 2, j), o1, m, l1)
                         + vn * Esquema.Face3(vn, b1, m, t1, Cor(i, j + 2)) - vs * Esquema.Face3(vs, Cor(i, j - 2), b1, m, t1);
            float3 r = m - a * (fluxo - m * (ue - uo + vn - vs));
            saida = new float4(Hlsl.Clamp(r, 0f, 1f), 0);
        }
        destino[j * nx + i] = saida;
    }
}

/// <summary>Junta velocidade, pressão e corante num buffer só: cada leitura da GPU tem um custo fixo alto.</summary>
[ThreadGroupSize(DefaultThreadGroupSizes.X)]
[GeneratedComputeShaderDescriptor]
internal readonly partial struct Empacotar(
    ReadWriteBuffer<float> u, ReadWriteBuffer<float> v, ReadWriteBuffer<float> p, ReadWriteBuffer<float4> c, ReadWriteBuffer<float> saida,
    int n, int nP, int nCor) : IComputeShader
{
    public void Execute()
    {
        int k = ThreadIds.X;
        saida[k] = u[k]; saida[n + k] = v[k];
        if (k < nP) saida[2 * n + k] = p[k];
        if (k < nCor)
        {
            int o = 2 * n + nP + 3 * k;
            saida[o] = c[k].X; saida[o + 1] = c[k].Y; saida[o + 2] = c[k].Z;
        }
    }
}
