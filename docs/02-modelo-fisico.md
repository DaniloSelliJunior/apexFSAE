# 2. Modelo físico

Este documento descreve **exatamente** o que o código calcula. Cada seção indica o arquivo em `src-tauri/src/`.

## 2.1 Convenções

- Eixos no corpo do carro, com origem no CG: **x para a frente, y para a esquerda**, z para cima.
- Guinada (ψ) e taxa de guinada (r) positivas no sentido anti-horário (curva à esquerda).
- Esterço positivo = para a esquerda. Ângulo de deriva α > 0 gera força lateral Fy > 0.
- Rodas sempre na ordem **[FL, FR, RL, RR]** (dianteira esquerda, dianteira direita, traseira esquerda, traseira direita).
- Os parâmetros são dados em mm, graus e kg (o sufixo do nome indica a unidade); internamente tudo é SI.

Grandezas derivadas do setup:

```text
L = entre-eixos       a = (1 − peso_na_frente)·L   (CG → eixo dianteiro)
                      b = peso_na_frente·L         (CG → eixo traseiro)
t_f, t_r = bitolas    h = altura do CG             m = massa com piloto
```

## 2.2 Estado e integração (`vehicle/dynamics.rs`, `sim.rs`)

Modelo plano de **3 graus de liberdade** (vx, vy, r) mais a posição (x, y, ψ) e duas acelerações filtradas
(ax, ay), num total de 8 estados. Integração por **Runge-Kutta de 4ª ordem com passo fixo de 1 ms** (1000 Hz).
A interface recebe o estado a 60 Hz.

Equações de movimento no referencial do corpo:

```text
m·(v̇x − vy·r) = ΣFx_corpo + resistência_x
m·(v̇y + vx·r) = ΣFy_corpo + resistência_y
Iz·ṙ          = Σ(x_i·Fy_i,corpo − y_i·Fx_i,corpo) + ΣMz_i
```

Posição das rodas em relação ao CG: dianteiras em x = +a, traseiras em x = −b; y = ±t/2.

As forças de cada pneu são calculadas no referencial da roda (esterçada de δ_i) e giradas para o corpo:

```text
Fx_corpo = Fx·cos δ − Fy·sin δ        Fy_corpo = Fx·sin δ + Fy·cos δ
```

## 2.3 Cinemática de cada roda e ângulo de deriva (`vehicle/dynamics.rs`, `vehicle/tires.rs`)

Velocidade do ponto de contato no corpo, girada para o referencial da roda:

```text
v_roda = (vx − r·y_i , vy + r·x_i)  →  gira por δ_i  →  (vxw, vyw)
α_i = atan2(−vyw, √(vxw² + V_EPS²))      V_EPS = 0,5 m/s
```

O `V_EPS` evita a divisão por zero com o carro parado. Abaixo de ~2 m/s o ângulo de deriva é qualitativo.

## 2.4 Transferência de carga (`vehicle/dynamics.rs`, `wheel_loads`)

Quase-estática, com as acelerações do corpo ax e ay:

```text
Carga estática por eixo:   W_f = m·g·b/L + DF·CP        W_r = m·g·a/L + DF·(1 − CP)
Longitudinal (por eixo):   ΔFz_long = m·ax·h/L           (acelerar passa carga para trás)
Lateral (por roda):        ΔFz_f = TLLTD·m·ay·h/t_f
                           ΔFz_r = (1 − TLLTD)·m·ay·h/t_r

Fz_FL = W_f/2 − ΔFz_long/2 − ΔFz_f        Fz_FR = W_f/2 − ΔFz_long/2 + ΔFz_f
Fz_RL = W_r/2 + ΔFz_long/2 − ΔFz_r        Fz_RR = W_r/2 + ΔFz_long/2 + ΔFz_r
```

- DF é a downforce (zero sem asa) e CP o centro de pressão (fração no eixo dianteiro); ver 2.8.
- O momento de rolagem m·ay·h é dividido entre os eixos pelo **TLLTD** (fração no eixo dianteiro). O modelo não
  calcula o TLLTD a partir de molas, barras e centros de rolagem: ele é uma entrada.
- Nenhuma carga fica negativa (`max(0)`). Quando uma roda levanta, a carga não é redistribuída.
- ax e ay entram como **estados filtrados** (1ª ordem, constante de tempo τ = 30 ms por padrão). Isso quebra a malha
  algébrica (Fz depende de ay, que depende de Fy, que depende de Fz) e representa a resposta finita da suspensão.

## 2.5 Pneu (`vehicle/tires.rs`)

Magic Formula de Pacejka para força lateral pura, com sensibilidade à carga:

```text
μ(Fz)  = μ_pico + (dμ/dFz)·(Fz − Fz0)                      (mínimo 0,3)
Cα(Fz) = c1·Fz0·sin(2·atan(Fz / (c2·Fz0)))                [N/rad]
D = μ(Fz)·Fz      B = Cα / (C·D)
Fy0 = D·sin(C·atan(B·α − E·(B·α − atan(B·α))))
```

- **μ cai com a carga** (dμ/dFz < 0) e **Cα cresce com a carga, mas satura**. É isso que faz a transferência de
  carga reduzir a aderência total de um eixo, base do efeito do TLLTD no equilíbrio do carro.
- C (fator de forma) e E (curvatura) controlam o formato da curva depois do pico.

**Força longitudinal combinada (elipse de atrito):** a força longitudinal Fx é imposta pelo controle de velocidade
(2.9) e limitada a ±μ·Fz. A força lateral é reduzida por:

```text
Fy = Fy0·√(1 − (Fx / (μ·Fz))²)
```

Prioridade para Fx: um pneu traseiro em tração máxima fica sem força lateral.

**Trail pneumático e momento auto-alinhante:**

```text
t_p(α) = t_p0·cos((π/2)·min(|α|/α_zero, 1))       Mz = −t_p·Fy
```

O trail é máximo em α = 0 e chega a zero em α_zero (11° por padrão). É por isso que o volante "alivia" perto do
limite. O Mz entra no momento de guinada do carro e no torque do volante.

**Indicadores por roda:**
- *Utilização* = √(Fx² + Fy²)/(μ·Fz): fração do atrito em uso.
- *Saturação* = |α|/α_pico, com o α do pico calculado analiticamente. Passa de 1 quando o pneu já está além do
  pico. É o que colore os vetores de força na pista, porque a utilização sozinha subestima um pneu que já passou
  do pico (Fy cai depois dele).

## 2.6 Cinemática da direção e Ackermann (`vehicle/steering.rs`)

1. O volante é limitado ao batente e à velocidade máxima de giro (900°/s por padrão) e convertido em ângulo médio
   de roda: `δm = δ_volante / SR`.
2. Ackermann ideal (centro de curva sobre o eixo traseiro): `cot(δ_ext) − cot(δ_int) = t_f / L`. Dado δm, resolve-se
   numericamente a diferença ideal `d* = δ_int − δ_ext`.
3. O setup aplica uma fração dela, mantendo a média:

```text
d = (Ackermann% / 100)·d*        δ_int = δm + d/2        δ_ext = δm − d/2
```

0% = paralelo, 100% = ideal, negativo = anti-Ackermann. A diferença cresce com δm² (não é linear).

**Limitação:** a fração de Ackermann e o steering ratio são constantes em todo o curso. Numa linkagem real os dois
variam com o ângulo. Ver o roadmap (curva de direção importada do CAD).

## 2.7 Torque no volante (`vehicle/steering.rs`, `sim.rs`)

Momento em torno do pino mestre de cada roda dianteira (Gillespie, *Fundamentals of Vehicle Dynamics*, cap. 8;
Milliken, *Race Car Vehicle Dynamics*, cap. 19):

```text
M_i = −(t_mec + t_p,i)·Fy_i            força lateral × trail total
      − s_i·d·Fx_i                     força longitudinal × scrub
      − Fz_i·d·sin(KPI)·sin δ_i        KPI: esterçar levanta o carro (sempre centraliza)
      + s_i·Fz_i·d·sin(caster)·cos δ_i caster: levanta um lado e abaixa o outro
```

- d = scrub radius (offset lateral do pino no solo); s_i = +1 na roda esquerda, −1 na direita.
- **Trail mecânico** a partir do caster e do offset do cubo: `t_mec = R·tan(caster) − offset/cos(caster)`, com R o
  raio carregado do pneu.
- O termo do caster se cancela com cargas iguais; somado nas duas rodas dá `(Fz_e − Fz_d)·d·sin(caster)·cos δ`,
  que centraliza em curva.

O torque sentido pelo piloto vem do **trabalho virtual**:

```text
T_volante = −Σ M_i · dδ_i/dδ_volante  +  T_atrito·tanh(ω_volante / 5°/s)
```

- A derivada dδ_i/dδ_volante é numérica, então o efeito do Ackermann na relação de cada roda está incluído.
- **Atrito da cremalheira:** torque de Coulomb contra o sentido de giro do volante, suavizado abaixo de 5°/s (com o
  volante parado o atrito real é indeterminado). Padrão 0 até ser medido.
- A telemetria mostra à parte a parcela das cargas verticais (KPI + caster), o "torque geom.".

**Não modelado:** torção do pneu parado (manobra de estacionamento), câmber induzido pelo esterço e a forma exata
do levantamento pelo KPI, que no modelo simplificado depende só do offset no solo (com scrub pequeno, a parcela é
pequena).

## 2.8 Aerodinâmica (`vehicle/params.rs`, `vehicle/dynamics.rs`)

```text
Arrasto:     F_arrasto = ½·ρ·CdA·|v|·v       (vetorial, oposto à velocidade)
Downforce:   DF = ½·ρ·CL·A·v²                (só com a asa ligada)
```

- Sem asa: CdA = `drag_cda_m2` e DF = 0.
- Com asa: CdA = `aero_cda_m2`, e a downforce é dividida entre os eixos pelo centro de pressão (CP) e igualmente
  entre as rodas de cada eixo (ver 2.4).
- Pela sensibilidade do pneu à carga, a aderência cresce menos que a downforce.
- Não entram: variação com altura ao solo, arfagem e o momento de arfagem do arrasto.

## 2.9 Controle de velocidade, tração e freio (`vehicle/dynamics.rs`)

O carro tem um "pé" automático que tenta manter a velocidade-alvo:

```text
Resistência ao rolamento: F_rol = Crr·m·g·tanh(|v| / 0,5)
Força pedida:             F = (F_arrasto + F_rol) + m·kp·(v_alvo − vx)
Limite de potência:       F ≤ P / max(vx, 2 m/s)          (só em tração)
```

- **Tração traseira, diferencial aberto:** as duas traseiras recebem o mesmo torque, então a força de cada uma é
  limitada pela roda com menos aderência (a interna, em curva): `Fx_cada = min(F/2, μ·Fz_RL, μ·Fz_RR)`.
- **Controle de tração** (desligado por padrão): limita a força motriz de cada roda traseira à aderência que sobra
  depois da força lateral atual, `Fx ≤ margem·μ·Fz·√(1 − (Fy0/(μ·Fz))²)`. Com ele o carro não roda ao acelerar em
  curva, mas também não sustenta velocidade tão perto do limite.
- **Freio:** força negativa dividida pelo balanço de freio (fração na frente), igual entre as rodas do eixo, cada
  uma limitada a μ·Fz. Sem ABS: roda travada perde a força lateral.
- Não há dinâmica de rotação da roda (escorregamento longitudinal): Fx é imposto diretamente.

Com o controle de tração desligado, subir a velocidade-alvo no meio da curva pode rodar o carro (com 45 kW isso
também aconteceria no carro real). O piloto automático mantém a velocidade constante, então isso não ocorre nas
provas.

## 2.10 Referências

- T. D. Gillespie, *Fundamentals of Vehicle Dynamics*, SAE, 1992 — cap. 6 (dirigibilidade em regime) e cap. 8 (direção).
- W. F. Milliken, D. L. Milliken, *Race Car Vehicle Dynamics*, SAE, 1995 — cap. 5–6 (dirigibilidade), 18 (transferência de carga), 19 (direção).
- H. B. Pacejka, *Tire and Vehicle Dynamics*, 3ª ed., Butterworth-Heinemann, 2012 — Magic Formula e sensibilidade à carga.
- ISO 4138 (regime permanente em curva) e ISO 7401 (resposta transitória a esterço) — base das manobras da análise.
- R. C. Coulter, *Implementation of the Pure Pursuit Path Tracking Algorithm*, CMU-RI-TR-92-01, 1992 — piloto automático.
