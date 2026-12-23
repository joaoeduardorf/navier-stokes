# Navier-Stokes na prática

Simulador interativo das equações de Navier-Stokes incompressíveis, em C# e WPF.
Requer Windows e o SDK do .NET 11. Uma placa de vídeo com DirectX 12 é opcional, mas permite malhas bem mais finas.
Única dependência: [ComputeSharp](https://github.com/Sergio0694/ComputeSharp), para o cálculo na GPU.

```powershell
dotnet run -c Release --project src/NavierStokes.App
```

## Laboratório 2D

Sete experimentos: cilindro, asa, degrau, cavidade com tampa, Kelvin-Helmholtz, caixa livre e fluido aquecido por baixo.

- **A equação no topo é interativa.** Clique num termo para ver onde ele age. A barra mostra a intensidade média, e a caixa de seleção tira o termo da equação.
- **Reynolds** controla a disputa entre inércia e viscosidade.
- **Comparar duas simulações** roda A e B em sincronia, cada uma com o seu Reynolds e os seus termos. As duas partem do mesmo
  estado, usam a mesma escala de cor e recebem os mesmos gestos do mouse.
- **Asa:** o ângulo de ataque muda com o fluido em movimento. **Varrer ângulos** mede a sustentação e o arrasto médios de 0° a 30°.
- **Aquecido por baixo:** o fluido quente sobe e forma células de convecção. O controle é o número de Rayleigh, e o gráfico de
  Nusselt mostra quantas vezes mais calor passa do que se o fluido estivesse parado.
- **Mouse:** arrastar empurra o fluido, o botão direito desenha obstáculos, Shift + direito apaga e a roda muda o pincel.

## O problema do milênio (3D)

Cinco começos: Taylor-Green, tubos antiparalelos, anéis em colisão, nó de trevo e Kida-Pelz. O programa acompanha a vorticidade máxima, a grandeza que teria de ir a infinito para a solução perder a suavidade.
A curva fica tracejada quando a malha deixa de resolver as menores estruturas. A simulação ilustra o problema; não prova nada sobre ele.

## Tornado

Tornado de laboratório: ar que gira devagar, empuxo no centro e chão com atrito, num cilindro com simetria em torno do eixo.
A energia da tempestade (CAPE) converte o resultado em km/h e na escala Fujita. Não reconstitui nenhum tornado real: a simetria
impede que ele se incline, ande ou se divida, e a viscosidade faz o papel da turbulência.

O cálculo (`FluidoGirante.cs`) guarda as velocidades radial e vertical e o momento angular em malha MAC, com o mesmo transporte
do 2D e pressão por método direto.

## Métodos

| | 2D (`Fluido2D.cs`) | 3D (`Fluido3D.cs`) |
|---|---|---|
| Espaço | Malha deslocada, volumes finitos, limitador de Koren | Pseudoespectral, corte de 2/3 |
| Tempo | Runge-Kutta 2 | Runge-Kutta 4 com fator integrante |
| Pressão | Gradiente conjugado com multigrid | Projeção exata em Fourier |

O 2D tem duas implementações do mesmo esquema: `Fluido2D.cs`, na CPU em precisão dupla, é a referência; `NavierStokes.Gpu`
repete os laços em shaders, em precisão simples, e resolve a pressão só com multigrid. A validação compara as duas.

Os obstáculos 2D são descritos pela distância até a superfície. Nas células que a parede corta, a vazão usa a fração aberta
de cada face e o atrito usa a distância real, então o contorno é liso mesmo em malhas grossas. A força sobre eles vem do
balanço de quantidade de movimento ao redor.

A temperatura entra pela aproximação de Boussinesq: ela só altera o peso do fluido (Prandtl 0,71, o do ar).

Limitações: com Reynolds alto a malha borra os turbilhões mais finos. A asa está num túnel estreito e com Re de até 5000, então a
curva por ângulo não é a de um avião: não há o estol brusco, e acima de 20° as médias ainda variam de uma medição para outra.

## Validação

```powershell
dotnet run -c Release --project src/NavierStokes.Validacao
```

Leva de um a alguns minutos, conforme a carga da máquina. Para rodar só uma parte, passe um trecho do título
(`-- 3D`, `-- Calor`, `-- Asa`, `-- Cilindro`, `-- GPU`). Compara com soluções exatas (Taylor-Green 2D, fluxo ABC), com os dados de Ghia et al. (1982)
para a cavidade, com o arrasto e a sustentação de Schäfer e Turek (1996) e a frequência de vórtices para o cilindro, com o Rayleigh crítico e o Nusselt de Clever e Busse (1974) para a
convecção, com a velocidade teórica de um anel de vórtice (Saffman, 1970), com um cilindro de tampa giratória (Bhaumik e Lakshmisha, 2007), e com o balanço de energia em 3D.

`NavierStokes.App --captura <pasta>` percorre as telas e salva uma imagem de cada. Para capturar só uma parte, acrescente
`cenas`, `asa`, `calor`, `comparar`, `3d`, `vortices` ou `tornado`.
