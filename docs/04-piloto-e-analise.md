# 4. Piloto automático e análise A × B

## 4.1 Piloto automático (`controllers/driver.rs`)

Não é inteligência artificial: é o **Pure Pursuit**, um algoritmo geométrico clássico de robótica. Ele não aprende
nada; faz uma conta de geometria a cada passo de 1 ms.

1. Cada prova tem uma **linha de referência** (tracejada em ciano na pista), com um ponto a cada 0,25 m:
   - **Skidpad:** círculo à esquerda de raio 9,125 m (padrão), 40 voltas.
   - **Slalom:** `y = 1,5·cos(π·x/espaçamento)`, com rampa de entrada e de saída, passando entre os cones.
2. O carro é projetado no trecho mais próximo da linha. Dessa projeção sai o **erro lateral** (distância com sinal
   até a linha), mostrado na telemetria e no CSV.
3. O piloto mira um ponto na linha à distância **L_d à frente**, que cresce com a velocidade:
   `L_d = 1,5 + 0,25·vx`, limitado entre 2,5 e 12 m. O ponto é interpolado entre os vértices, então o comando é
   contínuo e o torque no volante não fica serrilhado.
4. Calcula o arco que leva o **eixo traseiro** até esse ponto e o esterço que faz esse arco:

```text
δ = atan2(2·L·sin α, L_d)        volante = δ·SR
```

α é o ângulo entre o eixo do carro e a direção do ponto-alvo; L é o entre-eixos.

O piloto **não sabe nada de pneu**: esterça como se o carro fizesse exatamente o arco pedido. Perto do limite o
carro escorrega para fora (subesterço), o alvo fica "mais para dentro" e ele esterça mais. Por isso o **erro lateral
mede o subesterço**: setups que subesterçam mais têm erro maior na mesma prova.

O piloto vem ligado por padrão no Skidpad e no Slalom. Com ele ligado, o volante manual é ignorado.

## 4.2 Análise A × B (`analysis.rs`)

Roda manobras padronizadas fora da simulação em tempo real (~5 s por setup) e compara dois setups exatamente nas
mesmas condições: **A** é a referência (setup fixado ou salvo) e **B** é o setup do painel.

### Rampa de esterço a velocidade constante (ISO 4138)

Velocidade-alvo fixa (padrão 40 km/h) e volante subindo devagar (4°/s), quase em regime permanente. A rampa para
quando a aceleração lateral cai 15% abaixo do máximo.

Do trecho linear (0,1 g ≤ ay ≤ 0,5 g), por mínimos quadrados:

| Métrica | Cálculo | Como ler |
|---|---|---|
| **Gradiente de subesterço (roda)** | K = dδ/day − d(L·ay/v²)/day, em °/g | K > 0 subesterço, K = 0 neutro, K < 0 sobresterço |
| Gradiente de subesterço (volante) | K·SR | O mesmo, em graus de volante |
| **Gradiente de torque no volante** | dT/day, em N·m/g | "Peso" da direção no trecho linear |
| Gradiente de deriva do corpo | dβ/day, em °/g | Quanto o carro "abre" a traseira |

Do trecho inteiro:

| Métrica | Como ler |
|---|---|
| **Aceleração lateral máxima** | Limite do carro nessa velocidade (com o controle de velocidade mantendo o alvo) |
| Volante no ay máximo | Quanto volante o limite exige |
| **Pico de torque no volante** e a ay em que ocorre | Depois desse ponto o volante alivia: é o aviso de limite que o piloto sente |
| **Volta no Skidpad (estimada)** | `2π·R / √(ay_máx·g·R)`: volta em regime permanente no ay máximo, sem perdas de traçado |

### Rampa em alta velocidade

A mesma rampa numa segunda velocidade (padrão 70 km/h): gradiente de subesterço e ay máximo. Sem asa, o carro muda
pouco com a velocidade; com asa, a downforce aumenta a aderência e o centro de pressão muda o equilíbrio.

### Degrau de esterço (ISO 7401)

Em linha reta, o volante vai até a amplitude que dá **0,4 g em regime** (encontrada por iteração), na velocidade de
giro do setup. Em até 6 velocidades (padrão 30, 50 e 70 km/h). Tempos contados a partir de 50% do curso do volante:

| Métrica | Como ler |
|---|---|
| Tempo de resposta | Até a taxa de guinada chegar a 90% do regime. Menor = carro mais "esperto" |
| Tempo de pico | Até o pico da taxa de guinada |
| Sobressinal | Quanto a guinada passa do regime, em %. Alto = carro nervoso |
| Ganho de guinada | Guinada em regime por grau de volante |

O gráfico mostra a guinada normalizada (r / r_regime) ao longo do tempo para cada velocidade.

### Varredura de esterço em baixa velocidade

A 10 km/h, o volante vai do centro ao batente e volta, a 30°/s. É a situação de grampo.

| Métrica | Como ler |
|---|---|
| **Torque no batente** | Esforço do piloto no grampo |
| Parcela KPI + caster no batente | Quanto do torque vem da geometria (cargas verticais) |
| Histerese a meio curso | Torque indo − torque voltando. Inclui 2× o atrito da cremalheira **e** um laço da dinâmica do carro, que existe mesmo sem atrito |

### Métricas principais (tabela resumida)

Gradiente de subesterço (roda), gradiente de torque, ay máximo, pico de torque, volta no Skidpad estimada e torque
no batente. "Ver todas" mostra as 26.

### Sem interface

```bash
cd src-tauri
cargo run --release --no-default-features --example analise
```

Imprime as métricas do setup padrão.

## 4.3 Lendo uma comparação

- Diferenças grandes e consistentes (por exemplo, K dobra) são tendências confiáveis mesmo sem pneu calibrado.
- Diferenças pequenas (alguns %) podem inverter com o pneu real. Trate-as como "empate" até a calibração.
- O ay máximo com o controle de tração **desligado** mede o limite do setup; ligado, mede o limite que o carro
  consegue sustentar com tração conservadora (pode ser ~10% menor).
