# ApexFSAE

Simulador de direção e dinâmica lateral para protótipos Fórmula SAE (4 rodas, 3 GDL com transferência de carga).

- **Etapa 1** — núcleo de física em Rust: `params.rs`, `steering.rs`, `tires.rs`.
- **Etapa 2** — `dynamics.rs` (RK4, 1000 Hz), `sim.rs` e a ponte Tauri v2 em `lib.rs` (evento `telemetry-tick` a 60 Hz).
- **Etapa 3** — bancada visual (React + TypeScript + Tailwind + uPlot): carro de 4 rodas com vetores de força
  coloridos por saturação, Skidpad/Slalom, controle manual por mouse/teclado, sliders de setup em tempo real.
- **Etapa 4** — piloto automático Pure Pursuit (`controllers/driver.rs`) para Skidpad e Slalom, gráfico Fy × α com
  os pontos de operação das 4 rodas, e exportação da corrida em CSV (`telemetry/recorder.rs`).
- **Etapa 5** — análise automática e comparação de setups (`analysis.rs`, aba *Análise A × B*), todos os
  parâmetros editáveis no painel e setups salvos em arquivo.
- **Etapa 6** — torque completo no volante (KPI e caster com as cargas verticais, atrito da cremalheira),
  aerodinâmica opcional (downforce e centro de pressão), varredura de esterço em baixa velocidade e rampa em alta.
- **Identidade visual** da Fórmula Route (mesma paleta do Route-Telemetry-Converter), temas claro e escuro.

### Torque no volante (Etapa 6)

Momento em torno do pino mestre de cada roda (Gillespie, *Fundamentals of Vehicle Dynamics*, cap. 8; Milliken,
*RCVD*, cap. 19), levado ao volante por trabalho virtual:

```text
M_i = −(t_mec + t_pneu)·Fy − y_scrub·Fx − Fz·d·sin(KPI)·sin δ + s·Fz·d·sin(caster)·cos δ
```

`d` é o scrub radius (offset lateral do pino no solo) e `s` = +1 na roda esquerda, −1 na direita. O termo do KPI
centraliza sempre (esterçar levanta o carro); o do caster só aparece com cargas diferentes entre as rodas, como em
curva. A telemetria mostra essa parcela geométrica à parte (*Torque geom.*).

**Atrito da cremalheira** (`rack_friction_nm`, padrão 0): torque de Coulomb contra o sentido em que o volante gira,
suavizado abaixo de 5°/s. Como medir no carro: frente em cavaletes (rodas no ar), torquímetro no parafuso do
volante ou balança de bagagem puxando o aro na tangente (torque = força × raio), girando devagar para um lado e
para o outro em várias posições; atrito = (torque indo − torque voltando)/2.

Não modelado: torção do pneu parado (manobra de estacionamento), câmber induzido pelo esterço e a forma exata do
levantamento pelo KPI (no modelo simplificado ele depende só do offset no solo; com scrub pequeno, a parcela é
pequena — 0,13 N·m no batente no setup padrão).

### Aerodinâmica (opcional)

Desligada por padrão. Ligada: downforce = ½·ρ·CL·A·v², dividida entre os eixos pelo centro de pressão, e o arrasto
passa a usar o CdA com asa. Com a sensibilidade do pneu à carga, a aderência cresce menos que a downforce. Altura
ao solo e arfagem não entram.

### Setup: tudo editável, salvo em arquivo

Todo parâmetro do modelo está no painel da esquerda, com slider e caixa para digitar o valor exato (a caixa aceita
valores fora da faixa do slider; o Rust rejeita o que for fisicamente inválido e o erro aparece no topo do painel).
No topo ficam Direção, Suspensão, Massa e geometria e o liga/desliga da asa. *Avançado* (pneu, trem de força,
provas) e *Ajustes do simulador* (controle de tração, ganho do piloto, velocidade do volante, atraso da
transferência de carga — parâmetros do modelo, não do carro) ficam recolhidos. Os valores de fábrica são números
padrão típicos de FSAE: troque pelos do carro.

O app guarda o setup em uso e o restaura ao abrir. *Padrão* volta tudo aos valores de fábrica.

*Salvar* grava `apexfsae_setup_<nome>.json` em Downloads, com o carro e a geometria das provas. *Carregar* lista os
setups dessa pasta (para usar o setup de outra pessoa, copie o `.json` para lá). Campos que não existiam quando o
arquivo foi salvo recebem o valor padrão.

### Análise A × B

Manobras padronizadas, rodadas fora da simulação em tempo real (~5 s por setup):

- **Rampa de esterço a velocidade constante (ISO 4138):** gradiente de subesterço (roda e volante), gradiente de
  torque no volante, gradiente de deriva do corpo, ay máximo, pico de torque e a ay em que o volante começa a aliviar,
  e o tempo de volta no Skidpad estimado em regime permanente.
- **Degrau de esterço (ISO 7401)** em até 6 velocidades, com amplitude que dá ~0,4 g em regime: tempo de resposta
  (50% do volante → 90% da guinada), tempo de pico, sobressinal e ganho de guinada.
- **Rampa em alta velocidade** (padrão 70 km/h): gradiente de subesterço e ay máximo; mostra o efeito da asa.
- **Varredura em baixa velocidade** (padrão 10 km/h, 30°/s, centro → batente → centro): torque no batente, parcela
  KPI + caster e o laço ida/volta. Mesmo sem atrito há um laço pequeno, que vem da dinâmica do carro.

*A* é a referência (o setup atual fixado, ou um setup salvo); *B* é o que está no painel. A tabela mostra B − A e os
gráficos sobrepõem as curvas (A tracejado). Sem interface: `cargo run --release --no-default-features --example analise`
dentro de `src-tauri/`.

Os números servem para **comparar** setups. Como valores absolutos, valem as ressalvas de "Antes de confiar nos números".

### Piloto automático

Pure Pursuit a partir do eixo traseiro: `δ = atan2(2·L·sin α, L_d)`, com `L_d = clamp(1,5 + 0,25·vx, 2,5, 12)` m.
O carro é projetado no segmento mais próximo da trajetória e o alvo é interpolado entre vértices, então o comando é
contínuo (sem degraus no torque do volante). Ligado por padrão (*Piloto automático*) (indisponível no modo Livre); o volante manual é
ignorado enquanto o piloto estiver ativo. O erro lateral com sinal aparece na telemetria e no CSV.

### Controle de tração e caster

O controle de velocidade só libera para cada roda traseira a aderência que sobra depois da força lateral
(`traction_control`, **desligado por padrão**; `tc_margin` = 90% da sobra). Ligado, o carro não gira ao pedir
velocidade em curva, mas também não sustenta velocidade tão perto do limite: na rampa a 40 km/h a aceleração
lateral máxima cai de 1,33 g para 1,22 g. Desligado (padrão), subir a velocidade-alvo no meio da curva pode rodar o carro.

O trail mecânico não é mais um parâmetro solto: sai do caster e do offset do cubo,
`t = R·tan(caster) − offset/cos(caster)`.

### CSV

`Exportar CSV` grava `apexfsae_<epoch>.csv` na pasta Downloads (ou na home, se não existir). Separador vírgula, ponto
decimal, 100 Hz, até 10 min por corrida (o recorder descarta os mais antigos). 43 colunas: estado do carro, comandos,
erro lateral e, por roda (`fl_`, `fr_`, `rl_`, `rr_`): `fz_n, fx_n, fy_n, alpha_deg, delta_deg, saturation, utilization`.
Resetar a simulação limpa a gravação.

## Rodar

### 1. Pré-requisitos (uma vez só)

- **Rust:** `curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh`
- **Node.js 20 ou mais novo**
- **Bibliotecas do sistema:**
  - Fedora: `sudo dnf install webkit2gtk4.1-devel openssl-devel curl wget file libappindicator-gtk3-devel librsvg2-devel libxdo-devel`
    e `sudo dnf group install "c-development"`
  - Ubuntu/Debian: `sudo apt install libwebkit2gtk-4.1-dev build-essential curl wget file libxdo-dev libssl-dev libayatana-appindicator3-dev librsvg2-dev`
  - Windows: Visual Studio Build Tools com "Desenvolvimento para desktop com C++" e o WebView2 (já vem no Windows 11)

### 2. Rodar em modo de desenvolvimento

```bash
git clone https://github.com/DaniloSelliJunior/apexfsae
cd apexfsae
npm install
npm run tauri dev        # a 1ª compilação demora alguns minutos; as seguintes são rápidas
```

### 3. Gerar o executável e o instalador

```bash
npm run tauri build
```

Sai em `src-tauri/target/release/`:

| Sistema | Executável | Instaladores (`bundle/`) |
|---|---|---|
| Linux | `apex-fsae` | `.rpm` (Fedora), `.deb` (Ubuntu), `.AppImage` (roda em qualquer distro) |
| Windows | `apex-fsae.exe` | `.msi` e `-setup.exe` |

Cada sistema gera o próprio instalador: o `.exe`/`.msi` sai de um build feito no Windows. Para só um formato:
`npm run tauri build -- --bundles rpm` (ou `deb`, `appimage`, `msi`, `nsis`).

### Instaladores automáticos (GitHub Actions)

Sem precisar de um PC Windows: suba a versão em `src-tauri/tauri.conf.json` e crie uma tag.

```bash
git tag v0.2.0
git push origin v0.2.0
```

O workflow **Release** compila no Windows e no Linux do GitHub (~15 min) e cria uma release em **rascunho** com
`.exe`, `.msi`, `.rpm`, `.deb` e `.AppImage`. Confira em *Releases* e clique em *Publish release* para liberar o
download à equipe. Também dá para rodar à mão em *Actions → Release → Run workflow*. O workflow **Testes** roda os
testes da física e o build do frontend a cada push.

### Só a física (sem interface, sem bibliotecas gráficas)

```bash
cd src-tauri
cargo test --no-default-features
cargo run --release --no-default-features --example analise
```

Controles: **arraste ↔** na pista para esterçar (Shift = fino), **A/D** ou setas, **Espaço** centraliza,
roda do mouse = zoom. A simulação começa pausada: aperte **Iniciar**.

## Convenções (valem para todo o projeto)

- Eixos: x à frente, y à **esquerda**, guinada positiva = anti-horário, esterço positivo = esquerda.
- Wheels em `[FL, FR, RL, RR]`.
- `VehicleParams` em mm / graus / kg (sufixo no nome do campo); o cálculo usa SI internamente.
- α > 0 gera Fy > 0; Mz = −t_p·Fy (sempre restaurador).

## Comandos Tauri

| comando | argumentos (JS) | retorno |
|---|---|---|
| `get_params` | — | `VehicleParams` |
| `set_params` | `{ params }` | `void` ou erro (string) |
| `set_inputs` | `{ steeringWheelDeg, targetSpeedKmh }` | — |
| `reset_simulation` | `{ speedKmh? }` | — |
| `set_running` | `{ running }` | — |
| `get_state` | — | `VehicleState` |
| `set_driver` | `{ mode: "manual" \| "skidpad" \| "slalom", maneuver? }` | trajetória de referência (`[x, y][]`, decimada) ou erro |
| `get_tire_curves` | `{ fz: number[] }` (até 8 cargas, N) | curvas Fy(α), −25° a +25°, 101 pontos cada |
| `export_csv` | — | caminho do arquivo gravado |
| `run_analysis` | `{ params, maneuver?, config? }` | relatório da rampa e dos degraus (assíncrono) |
| `save_setup` | `{ name, content }` | caminho do `.json` gravado em Downloads |
| `list_setups` | — | setups `apexfsae_setup_*.json` de Downloads |
| `load_setup` | `{ file }` | conteúdo JSON de um setup listado |

Evento: `telemetry-tick` → `VehicleState` (tipos em `src/types/telemetry.ts`).

## O que NÃO está modelado

- Altura de roll center, cambagem, compliance, torção do pneu parado.
- Downforce (só arrasto).
- Diferencial: só ABERTO (torque igual nas duas traseiras; a roda interna limita a tração). Travado ou
  autoblocante exige dinâmica de rotação das rodas, que ainda não existe.
- Abaixo de ~2 m/s o ângulo de deriva é qualitativo.

## Antes de confiar nos números

As posições dos cones do Skidpad são aproximadas (espaçamento ~3 m): confira o regulamento vigente.
Os parâmetros de Pacejka (`TireParams::default`) são **ordens de grandeza** para um Hoosier 18x7.5-10,
não dados medidos. Correlacione com o TTC antes de tirar conclusões de setup. Os ícones em
`src-tauri/icons/` são provisórios (`cargo tauri icon <png>` gera o conjunto completo).
