# 3. Parâmetros

Todos os parâmetros abaixo são **entradas**: editáveis no painel de setup, salvos no arquivo de setup e
restaurados ao abrir o app. A "faixa aceita" é a validação do Rust (`VehicleParams::validate`, em
`src-tauri/src/vehicle/params.rs`): fora dela o valor é recusado e o erro aparece no painel.

**Os valores padrão são valores típicos de um FSAE, não do carro da Route.** A coluna "Quem fornece" indica com quem
conseguir o valor real. Os que mais mudam os resultados: **pneu, tipo de diferencial e TLLTD**.

## Direção

| Painel | Campo | Unid. | Padrão | Faixa aceita | Significado | Quem fornece |
|---|---|---|---|---|---|---|
| Curso do volante | `steering_lock_deg` | ° | 135 | 30 – 720 | Ângulo do volante até o batente, para cada lado | Direção (CAD) |
| Steering ratio | `steering_ratio` | :1 | 5,0 | 1 – 30 | Graus de volante por grau de roda (ângulo médio das duas rodas) | Direção (CAD) |
| Ackermann | `ackermann_pct` | % | 80 | −100 – 200 | Fração do Ackermann ideal. 0 = paralelo, 100 = ideal, negativo = anti | Direção (CAD) |
| Caster | `caster_deg` | ° | 4,5 | 0 – 15 | Inclinação do pino mestre na vista lateral | Suspensão (CAD) |
| Offset do cubo | `caster_offset_mm` | mm | 0 | −30 – 60 | Centro da roda à frente do eixo do pino; positivo reduz o trail | Suspensão (CAD) |
| Scrub radius | `scrub_radius_mm` | mm | 15 | −60 – 100 | Distância lateral entre o eixo do pino e o contato do pneu, no solo | Suspensão (CAD) |
| KPI | `kpi_deg` | ° | 5,0 | 0 – 20 | Inclinação do pino mestre na vista frontal | Suspensão (CAD) |
| Atrito da cremalheira | `rack_friction_nm` | N·m | 0 | 0 – 20 | Atrito da cremalheira e da coluna, medido no volante | Medir no carro (abaixo) |

O **trail mecânico** não é uma entrada: sai do caster, do offset e do raio do pneu
(`t = R·tan(caster) − offset/cos(caster)`, 18,0 mm no padrão). A combinação precisa dar entre −20 e 80 mm.

**Como medir o atrito da cremalheira:** frente do carro em cavaletes (rodas no ar). Com um torquímetro no parafuso
do volante, ou uma balança de bagagem puxando o aro na tangente (torque = força × raio), gire devagar e com
velocidade constante em várias posições (centro, ±30°, ±60°, ±90°, perto do batente), indo e voltando. Em cada
posição, **atrito = (torque indo − torque voltando) / 2**. Repita 3 vezes e use a média.

## Suspensão

| Painel | Campo | Unid. | Padrão | Faixa aceita | Significado | Quem fornece |
|---|---|---|---|---|---|---|
| TLLTD dianteiro | `tlltd_front` | % | 52 | 0 – 100 | Fração da transferência de carga lateral que passa pelo eixo dianteiro. Mais na frente = mais subesterço | Suspensão (molas, barras, centros de rolagem) |

## Massa e geometria

| Painel | Campo | Unid. | Padrão | Faixa aceita | Significado | Quem fornece |
|---|---|---|---|---|---|---|
| Massa com piloto | `mass_kg` | kg | 270 | 100 – 600 | Massa total em ordem de marcha, com piloto | Chassi (pesagem) |
| Peso na frente | `front_weight_dist` | % | 48 | 30 – 70 | Fração do peso sobre o eixo dianteiro | Balança nas 4 rodas |
| Altura do CG | `cg_height_mm` | mm | 280 | 100 – 600 | Altura do centro de gravidade em relação ao solo | Chassi (CAD com massas ou pesagem inclinada) |
| Entre-eixos | `wheelbase_mm` | mm | 1550 | 1000 – 3000 | Distância entre eixos (regulamento FSAE: mínimo 1525 mm) | Chassi (CAD) |
| Bitola dianteira | `track_front_mm` | mm | 1200 | 800 – 2000 | Distância entre os centros dos pneus dianteiros | Suspensão (CAD) |
| Bitola traseira | `track_rear_mm` | mm | 1180 | 800 – 2000 | Idem, traseira | Suspensão (CAD) |
| Inércia em guinada | `yaw_inertia_kgm2` | kg·m² | 110 | 20 – 600 | Momento de inércia em torno do eixo vertical pelo CG | Chassi (CAD com massas) |

## Aerodinâmica (opcional)

| Painel | Campo | Unid. | Padrão | Faixa aceita | Significado | Quem fornece |
|---|---|---|---|---|---|---|
| Carro com asa | `aero_enabled` | — | desligado | — | Liga a downforce e troca o CdA pelo da asa | — |
| CL·A | `aero_cla_m2` | m² | 3,0 | 0 – 10 | Coeficiente de downforce × área | Aero (CFD/túnel) |
| Centro de pressão | `aero_cop_front` | % | 46 | 10 – 90 | Fração da downforce no eixo dianteiro | Aero |
| CdA com asa | `aero_cda_m2` | m² | 1,5 | 0 – 5 | Arrasto com o pacote aerodinâmico | Aero |

## Avançado — Pneu (Magic Formula)

Os coeficientes padrão são **ordens de grandeza** para um Hoosier 18×7,5-10, não dados medidos. Devem ser
substituídos pelos ajustados com os dados do TTC (*Tire Test Consortium*), com fator de escala para asfalto.

| Painel | Campo | Unid. | Padrão | Faixa aceita | Significado |
|---|---|---|---|---|---|
| μ de pico | `tire.mu_peak` | — | 1,55 | 0,5 – 3,0 | Atrito de pico na carga nominal |
| Carga nominal Fz0 | `tire.fz0_n` | N | 700 | 200 – 3000 | Carga de referência dos coeficientes |
| dμ/dFz | `tire.mu_load_slope` | 1/N | −2,0×10⁻⁴ | −1×10⁻³ – 0 | Sensibilidade do atrito à carga (painel em ×10⁻⁴/N) |
| Rigidez c1 | `tire.cs_c1` | — | 30 | 5 – 100 | Escala da rigidez de curvatura Cα |
| Rigidez c2 | `tire.cs_c2` | — | 1,8 | 0,3 – 10 | Carga (em Fz0) em que Cα satura |
| Fator de forma C | `tire.shape_c` | — | 1,4 | 1,05 – 2,5 | Formato da curva Fy × α |
| Fator de curvatura E | `tire.curvature_e` | — | −1,0 | −5 – 1 | Queda depois do pico |
| Trail pneumático em α = 0 | `tire.pneumatic_trail0_mm` | mm | 30 | 0 – 100 | Braço do momento auto-alinhante |
| α em que o trail zera | `tire.trail_zero_alpha_deg` | ° | 11 | 2 – 30 | Onde o volante "alivia" |
| Raio carregado | `tire.radius_mm` | mm | 228,6 | 150 – 400 | Raio do pneu sob carga (o padrão é o raio nominal de 18") |

**Quem fornece:** quem cuida de pneus/dinâmica veicular. Pergunte qual pneu e pressão a equipe usa e se há acesso
aos dados do TTC.

## Avançado — Trem de força e resistências

| Painel | Campo | Unid. | Padrão | Faixa aceita | Significado | Quem fornece |
|---|---|---|---|---|---|---|
| Potência nas rodas | `power_kw` | kW | 45 | 1 – 300 | Potência disponível no chão | Powertrain |
| Balanço de freio | `brake_bias_front` | % | 60 | 0 – 100 | Fração da força de frenagem na frente | Freios |
| CdA (sem asa) | `drag_cda_m2` | m² | 1,1 | 0 – 5 | Área × coeficiente de arrasto | Aero |
| Densidade do ar | `air_density` | kg/m³ | 1,2 | 0,5 – 2,0 | Condição do dia (não é do carro) | — |
| Resistência ao rolamento | `rolling_resistance` | — | 0,015 | 0 – 0,1 | Coeficiente Crr | Pneu |

O modelo assume **tração traseira com diferencial aberto** (fixo no código). Se o carro usa autoblocante ou travado,
o comportamento em curva muda bastante: avise para entrar no roadmap.

## Avançado — Provas

Valores do regulamento FSAE; só mude se a prova for diferente.

| Painel | Campo | Unid. | Padrão | Faixa aceita | Significado |
|---|---|---|---|---|---|
| Raio do Skidpad | `skidpad_radius_m` | m | 9,125 | 3 – 50 | Raio da linha média (diâmetros de 15,25 e 21,25 m) |
| Largura do Skidpad | `skidpad_width_m` | m | 3,0 | 1 – 10 | Distância entre os círculos de cones |
| Espaçamento do slalom | `slalom_spacing_m` | m | 9 | 3 – 30 | Distância entre cones |
| Desvio do slalom | `slalom_amp_m` | m | 1,5 | 0,2 – 5 | Afastamento da linha em relação aos cones (menor que metade do espaçamento) |
| Número de cones | `slalom_cones` | — | 8 | 2 – 40 | |

## Ajustes do simulador

**Não são números do carro**: controlam o piloto virtual e o modelo numérico. Não precisam vir da equipe.

| Painel | Campo | Unid. | Padrão | Faixa aceita | Significado |
|---|---|---|---|---|---|
| Controle de tração | `traction_control` | — | desligado | — | Limita a tração à aderência que sobra (ver [modelo físico, seção 2.9](02-modelo-fisico.md)) |
| Margem do controle de tração | `tc_margin` | % | 90 | 10 – 100 | Fração da sobra liberada |
| Ganho do controle de velocidade | `speed_kp` | 1/s | 2,0 | 0,1 – 20 | Quão agressivo é o "pé" automático |
| Velocidade máx. do volante | `steer_rate_limit_deg_s` | °/s | 900 | 50 – 5000 | Limite de giro do volante (braço do piloto) |
| Atraso da transferência de carga | `load_transfer_tau_s` | ms | 30 | 5 – 500 | Constante de tempo do filtro de ax e ay (2.4) |

## Constantes fixas no código

| Constante | Valor | Onde | O que é |
|---|---|---|---|
| `DT` | 1 ms | `sim.rs` | Passo de integração |
| `V_EPS` | 0,5 m/s | `vehicle/tires.rs` | Regularização do ângulo de deriva em baixa velocidade |
| `FRICTION_SMOOTH_DEG_S` | 5 °/s | `sim.rs` | Suavização do atrito da cremalheira |
| Lookahead do piloto | 1,5 + 0,25·v, entre 2,5 e 12 m | `controllers/driver.rs` | Distância até o ponto-alvo |
| Gravação do CSV | 100 Hz, até 60 000 amostras (10 min) | `telemetry/recorder.rs` | |
| Tração | traseira, diferencial aberto | `vehicle/dynamics.rs` | |
