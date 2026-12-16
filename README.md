# ApexFSAE

Simulador de direção e dinâmica lateral para protótipos Fórmula SAE (4 rodas, 3 GDL com transferência de carga).

- **Etapa 1** — núcleo de física em Rust: `params.rs`, `steering.rs`, `tires.rs`.
- **Etapa 2** — `dynamics.rs` (RK4, 1000 Hz), `sim.rs` e a ponte Tauri v2 em `lib.rs` (evento `telemetry-tick` a 60 Hz).
- **Etapa 3** — bancada visual (React + TypeScript + Tailwind + uPlot): carro de 4 rodas com vetores de força
  coloridos por saturação, Skidpad/Slalom, controle manual por mouse/teclado, sliders de setup em tempo real.
- **Etapa 4** — piloto automático Pure Pursuit (`controllers/driver.rs`) para Skidpad e Slalom, gráfico Fy × α com
  os pontos de operação das 4 rodas, e exportação da corrida em CSV (`telemetry/recorder.rs`).

### Piloto automático

Pure Pursuit a partir do eixo traseiro: `δ = atan2(2·L·sin α, L_d)`, com `L_d = clamp(1,5 + 0,25·vx, 2,5, 12)` m.
O carro é projetado no segmento mais próximo da trajetória e o alvo é interpolado entre vértices, então o comando é
contínuo (sem degraus no torque do volante). Ligue em *Piloto IA* (indisponível no modo Livre); o volante manual é
ignorado enquanto o piloto estiver ativo. O erro lateral com sinal aparece na telemetria e no CSV.

### Controle de tração e caster

O controle de velocidade só libera para cada roda traseira a aderência que sobra depois da força lateral
(`traction_control`, ligado por padrão, com 90% da sobra). Com ele o carro não gira ao pedir velocidade em
curva, mas também não sustenta velocidade tão perto do limite: na rampa a 40 km/h a aceleração lateral
máxima cai de 1,33 g para 1,22 g. Para medir o limite lateral puro do setup, desligue.

O trail mecânico não é mais um parâmetro solto: sai do caster e do offset do cubo,
`t = R·tan(caster) − offset/cos(caster)`.

### CSV

`Exportar CSV` grava `apexfsae_<epoch>.csv` na pasta Downloads (ou na home, se não existir). Separador vírgula, ponto
decimal, 100 Hz, até 10 min por corrida (o recorder descarta os mais antigos). 43 colunas: estado do carro, comandos,
erro lateral e, por roda (`fl_`, `fr_`, `rl_`, `rr_`): `fz_n, fx_n, fy_n, alpha_deg, delta_deg, saturation, utilization`.
Resetar a simulação limpa a gravação.

## Rodar

```bash
# Só a física (não precisa de Tauri nem de libs gráficas)
cd src-tauri
cargo test --no-default-features
cargo test --no-default-features --test validation -- --nocapture   # números da validação

# App completo
npm install
npm run tauri dev
```

Controles: **arraste ↔** na pista para esterçar (Shift = fino), **A/D** ou setas, **Espaço** centraliza,
roda do mouse = zoom. A simulação começa pausada: aperte **Iniciar**.

Linux: `sudo apt install libwebkit2gtk-4.1-dev libgtk-3-dev libsoup-3.0-dev librsvg2-dev`.
Windows: WebView2 (já vem no Windows 11).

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
| `set_driver` | `{ mode: "manual" \| "skidpad" \| "slalom", slalomSpacingM? }` | trajetória de referência (`[x, y][]`, decimada) ou erro |
| `get_tire_curves` | `{ fz: number[] }` (até 8 cargas, N) | curvas Fy(α), −25° a +25°, 101 pontos cada |
| `export_csv` | — | caminho do arquivo gravado |

Evento: `telemetry-tick` → `VehicleState` (tipos em `src/types/telemetry.ts`).

## O que NÃO está modelado

- Altura de roll center, cambagem, compliance, KPI/jacking, atrito da cremalheira.
- Downforce (só arrasto).
- Diferencial: só ABERTO (torque igual nas duas traseiras; a roda interna limita a tração). Travado ou
  autoblocante exige dinâmica de rotação das rodas, que ainda não existe.
- Abaixo de ~2 m/s o ângulo de deriva é qualitativo.

## Antes de confiar nos números

As posições dos cones do Skidpad são aproximadas (espaçamento ~3 m): confira o regulamento vigente.
Os parâmetros de Pacejka (`TireParams::default`) são **ordens de grandeza** para um Hoosier 18x7.5-10,
não dados medidos. Correlacione com o TTC antes de tirar conclusões de setup. Os ícones em
`src-tauri/icons/` são provisórios (`cargo tauri icon <png>` gera o conjunto completo).
