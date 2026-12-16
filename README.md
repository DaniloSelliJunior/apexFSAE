# ApexFSAE

Simulador de direção e dinâmica lateral para protótipos Fórmula SAE (4 rodas, 3 GDL com transferência de carga).

- **Etapa 1** — núcleo de física em Rust: `params.rs`, `steering.rs`, `tires.rs`.
- **Etapa 2** — `dynamics.rs` (RK4, 1000 Hz), `sim.rs` e a ponte Tauri v2 em `lib.rs` (evento `telemetry-tick` a 60 Hz).
- **Etapa 3** — bancada visual (React + TypeScript + Tailwind + uPlot): carro de 4 rodas com vetores de força
  coloridos por saturação, Skidpad/Slalom, controle manual por mouse/teclado, sliders de setup em tempo real.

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

Evento: `telemetry-tick` → `VehicleState` (tipos em `src/types/telemetry.ts`).

## O que NÃO está modelado

- Altura de roll center, cambagem, compliance, KPI/jacking, atrito da cremalheira.
- Downforce (só arrasto); diferencial travado 50/50.
- Abaixo de ~2 m/s o ângulo de deriva é qualitativo.

## Antes de confiar nos números

As posições dos cones do Skidpad são aproximadas (espaçamento ~3 m): confira o regulamento vigente.
Os parâmetros de Pacejka (`TireParams::default`) são **ordens de grandeza** para um Hoosier 18x7.5-10,
não dados medidos. Correlacione com o TTC antes de tirar conclusões de setup. Os ícones em
`src-tauri/icons/` são provisórios (`cargo tauri icon <png>` gera o conjunto completo).
