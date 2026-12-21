# 6. Arquitetura do código

## 6.1 Visão geral

```text
┌──────────── Interface (React + TypeScript, src/) ─────────────┐
│ SetupPanel │ TrackCanvas + PlaybackBar │ TelemetryDeck │ AnalysisView │
└──────┬─────────────────────▲──────────────────────────────────┘
       │ invoke (comandos)   │ evento telemetry-tick (60 Hz)
┌──────▼─────────────────────┴──── Tauri (src-tauri/src/lib.rs) ─┐
│ thread da simulação: passos fixos de 1 ms, relógio real         │
│ Simulator ── Driver (piloto) ── Recorder (CSV)                  │
│      └── vehicle: params · steering · tires · dynamics          │
│ analysis.rs (manobras A × B, em thread separada)                │
└─────────────────────────────────────────────────────────────────┘
```

A física é Rust puro e não depende do Tauri: com `--no-default-features` ela compila e é testada sem nenhuma
biblioteca gráfica.

## 6.2 Arquivos

### Física e backend (`src-tauri/`)

| Arquivo | Responsabilidade |
|---|---|
| `src/vehicle/params.rs` | `VehicleParams`, `TireParams`, `ManeuverParams`: valores padrão, unidades, validação |
| `src/vehicle/tires.rs` | Magic Formula, atrito combinado, trail pneumático, saturação, curvas Fy × α |
| `src/vehicle/steering.rs` | Ackermann, ângulos das rodas, torque no volante (trabalho virtual) |
| `src/vehicle/dynamics.rs` | Cargas nas rodas, forças, controle de velocidade, derivadas do estado, RK4 |
| `src/sim.rs` | `Simulator`: estado, limite de giro do volante, atrito da cremalheira, piloto, `VehicleState` enviado à interface |
| `src/controllers/driver.rs` | Linhas de referência (Skidpad, Slalom) e o Pure Pursuit |
| `src/analysis.rs` | Rampa, degrau e varredura; métricas da análise A × B |
| `src/telemetry/recorder.rs` | Gravação a 100 Hz e geração do CSV |
| `src/lib.rs` | Comandos Tauri, thread da simulação, arquivos de setup e CSV |
| `tests/validation.rs` | Comparação com a teoria (modelo de bicicleta, regime em curva) |
| `tests/pilot.rs` | Piloto automático no Skidpad e no Slalom |
| `examples/analise.rs` | Análise pela linha de comando |
| `tauri.conf.json` | Janela, versão do app, instaladores |

### Interface (`src/`)

| Arquivo | Responsabilidade |
|---|---|
| `App.tsx` | Estado geral, abas, salvar/carregar, setup guardado entre sessões |
| `components/SetupPanel.tsx` | Painel de setup (lista `GROUPS` com todos os campos) |
| `components/TrackCanvas.tsx`, `lib/drawScene.ts`, `lib/tracks.ts` | Desenho da pista, cones, carro e vetores de força |
| `components/PlaybackBar.tsx` | Provas, velocidade, iniciar/resetar, piloto, CSV |
| `components/TelemetryDeck.tsx`, `TireChart.tsx` | Leituras, gráficos ao vivo e Fy × α |
| `components/AnalysisView.tsx`, `XYChart.tsx` | Aba de análise A × B |
| `components/SetupPicker.tsx` | Lista de setups salvos em Downloads |
| `hooks/useSteering.ts` | Volante por mouse e teclado |
| `lib/api.ts` | Chamadas aos comandos Tauri |
| `lib/store.ts` | Buffer de telemetria fora do React (desempenho) |
| `lib/theme.ts`, `index.css` | Temas claro e escuro, cores da equipe |
| `types/telemetry.ts` | Tipos que espelham as structs do Rust |

## 6.3 Comandos Tauri

| Comando | Argumentos (JS) | Retorno |
|---|---|---|
| `get_params` | — | `VehicleParams` |
| `set_params` | `{ params }` | ok ou erro de validação |
| `set_inputs` | `{ steeringWheelDeg, targetSpeedKmh }` | — |
| `reset_simulation` | `{ speedKmh? }` | — |
| `set_running` | `{ running }` | — |
| `get_state` | — | `VehicleState` |
| `set_driver` | `{ mode: "manual" \| "skidpad" \| "slalom", maneuver? }` | linha de referência `[x, y][]` |
| `get_tire_curves` | `{ fz: number[] }` | curvas Fy(α) de −25° a +25° |
| `export_csv` | — | caminho do CSV |
| `run_analysis` | `{ params, maneuver?, config? }` | relatório da análise (assíncrono) |
| `save_setup` | `{ name, content }` | caminho do `.json` |
| `list_setups` | — | setups em Downloads |
| `load_setup` | `{ file }` | JSON do setup |

Evento `telemetry-tick`: `VehicleState` a 60 Hz. Os argumentos são camelCase no JS e snake_case no Rust.

## 6.4 Formatos de arquivo

**Setup** (`apexfsae_setup_<nome>.json`, em Downloads):

```json
{
  "format": "apexfsae-setup",
  "version": 1,
  "name": "E25-base",
  "saved_at": "2026-12-20T20:00:00.000Z",
  "vehicle": { "mass_kg": 270, "...": "todos os campos de VehicleParams" },
  "maneuver": { "skidpad_radius_m": 9.125, "...": "geometria das provas" }
}
```

Campos ausentes (arquivos de versões antigas) recebem o valor padrão ao carregar.

**CSV** (`apexfsae_<epoch>.csv`, em Downloads): vírgula como separador, ponto decimal, 100 Hz, até 10 minutos.
43 colunas:

- `t_s, x_m, y_m, yaw_deg, vx_ms, vy_ms, speed_kmh, yaw_rate_deg_s, ax_g, ay_g, body_slip_deg,
  steering_wheel_deg, steering_torque_nm, target_speed_kmh, cross_track_m`
- por roda (`fl_`, `fr_`, `rl_`, `rr_`): `fz_n, fx_n, fy_n, alpha_deg, delta_deg, saturation, utilization`

## 6.5 Como adicionar um parâmetro

1. `src-tauri/src/vehicle/params.rs`: campo com unidade no nome, valor em `Default` e faixa em `validate`.
2. Usar o campo na física e criar um teste.
3. `src/types/telemetry.ts`: o mesmo campo em `VehicleParams`.
4. `src/components/SetupPanel.tsx`: entrada no grupo certo de `GROUPS`.
5. `docs/03-parametros.md` e uma linha no `CHANGELOG.md`.

Setups salvos antes recebem o padrão do campo novo ao serem carregados.

## 6.6 Integração contínua (`.github/workflows/`)

- `tests.yml` — a cada push em `main`: testes da física e build do frontend.
- `release.yml` — manual (*Actions → Release → Run workflow*) ou por tag `v*`: compila no Windows e no Linux e cria
  uma release em rascunho com os instaladores. Ver [Releases](releases.md).

## 6.7 Desenvolvimento

Ver o [README](../README.md#desenvolvimento) para pré-requisitos, `npm run tauri dev` e build local.
