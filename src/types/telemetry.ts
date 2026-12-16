// Espelho das structs Rust (src-tauri/src/sim.rs e vehicle/params.rs).
// Nomes e unidades iguais aos do JSON: mantenha os dois lados sincronizados.

export interface WheelState {
  fz_n: number;
  fx_n: number;
  fy_n: number;
  alpha_deg: number;
  delta_deg: number;
  mu: number;
  /** √(Fx²+Fy²)/(μFz). Cai depois do pico: não use sozinho para detectar saturação. */
  utilization: number;
  /** |α|/α_pico. 1 = no pico, > 1 = escorregando. Use para colorir o vetor (verde → vermelho). */
  saturation: number;
  pneumatic_trail_mm: number;
}

/** Ordem das rodas em `VehicleState.wheels`. */
export const WHEEL = { FL: 0, FR: 1, RL: 2, RR: 3 } as const;

/** Evento Tauri `telemetry-tick`, emitido a ~60 Hz. */
export interface VehicleState {
  t: number;
  x: number;
  y: number;
  yaw_deg: number;
  vx: number;
  vy: number;
  speed_kmh: number;
  yaw_rate_deg_s: number;
  ax_g: number;
  ay_g: number;
  body_slip_deg: number;
  steering_wheel_deg: number;
  steering_torque_nm: number;
  wheels: [WheelState, WheelState, WheelState, WheelState];
  target_speed_kmh: number;
  /** true quando o piloto virtual está dirigindo. */
  driver_active: boolean;
  /** Erro lateral ao caminho [m] (+ = à esquerda). 0 no modo manual. */
  cross_track_m: number;
  /** Ponto de lookahead do piloto [m]; null no modo manual. */
  lookahead: [number, number] | null;
}

export interface TireParams {
  fz0_n: number;
  mu_peak: number;
  mu_load_slope: number;
  shape_c: number;
  curvature_e: number;
  cs_c1: number;
  cs_c2: number;
  pneumatic_trail0_mm: number;
  trail_zero_alpha_deg: number;
  radius_mm: number;
}

export interface VehicleParams {
  mass_kg: number;
  front_weight_dist: number;
  wheelbase_mm: number;
  track_front_mm: number;
  track_rear_mm: number;
  cg_height_mm: number;
  yaw_inertia_kgm2: number;
  steering_lock_deg: number;
  steering_ratio: number;
  ackermann_pct: number;
  caster_deg: number;
  caster_offset_mm: number;
  scrub_radius_mm: number;
  tlltd_front: number;
  load_transfer_tau_s: number;
  tire: TireParams;
  drag_cda_m2: number;
  air_density: number;
  rolling_resistance: number;
  traction_control: boolean;
  power_kw: number;
  brake_bias_front: number;
  speed_kp: number;
}

/**
 * Comandos Tauri disponíveis (invoke):
 *   get_params()                                   -> VehicleParams
 *   set_params({ params })                         -> void | erro (string pt-BR)
 *   set_inputs({ steeringWheelDeg, targetSpeedKmh })
 *   reset_simulation({ speedKmh? })
 *   set_running({ running })
 *   get_state()                                    -> VehicleState
 *   set_driver({ mode, slalomSpacingM? })          -> [x, y][]  (prévia do caminho; [] no manual)
 *   get_tire_curves({ fz })                        -> [α°, Fy N][][]  (uma curva por Fz)
 *   export_csv()                                   -> caminho do arquivo salvo em Downloads
 *
 * Atenção: o Tauri converte os nomes dos argumentos de snake_case (Rust) para camelCase (JS).
 */
