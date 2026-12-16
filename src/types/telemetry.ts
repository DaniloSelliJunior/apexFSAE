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
  steering_torque_vertical_nm: number;
  steering_rate_deg_s: number;
  downforce_n: number;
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
  kpi_deg: number;
  rack_friction_nm: number;
  tlltd_front: number;
  load_transfer_tau_s: number;
  tire: TireParams;
  aero_enabled: boolean;
  aero_cla_m2: number;
  aero_cop_front: number;
  aero_cda_m2: number;
  drag_cda_m2: number;
  air_density: number;
  rolling_resistance: number;
  traction_control: boolean;
  tc_margin: number;
  steer_rate_limit_deg_s: number;
  power_kw: number;
  brake_bias_front: number;
  speed_kp: number;
}

/** Geometria das provas (salva junto no arquivo de setup). Espelha `ManeuverParams` no Rust. */
export interface ManeuverParams {
  skidpad_radius_m: number;
  skidpad_width_m: number;
  slalom_spacing_m: number;
  slalom_amp_m: number;
  slalom_cones: number;
}

export const DEFAULT_MANEUVER: ManeuverParams = {
  skidpad_radius_m: 9.125,
  skidpad_width_m: 3,
  slalom_spacing_m: 9,
  slalom_amp_m: 1.5,
  slalom_cones: 8,
};

/** Arquivo de setup salvo em disco. */
export interface SetupFile {
  format: 'apexfsae-setup';
  version: 1;
  name: string;
  saved_at: string;
  vehicle: VehicleParams;
  maneuver: ManeuverParams;
}

// ---- Etapa 5: análise (espelha src-tauri/src/analysis.rs) ----

export interface AnalysisConfig {
  ramp_speed_kmh: number;
  ramp_rate_deg_s: number;
  step_speeds_kmh: number[];
  step_ay_g: number;
  ramp_speed_high_kmh: number;
  sweep_speed_kmh: number;
  sweep_rate_deg_s: number;
}

export interface RampPoint {
  ay_g: number;
  steering_wheel_deg: number;
  delta_deg: number;
  steering_torque_nm: number;
  body_slip_deg: number;
  speed_kmh: number;
}

export interface RampResult {
  speed_kmh: number;
  understeer_gradient_deg_g: number;
  understeer_gradient_sw_deg_g: number;
  torque_gradient_nm_g: number;
  body_slip_gradient_deg_g: number;
  ay_max_g: number;
  sw_at_ay_max_deg: number;
  speed_at_ay_max_kmh: number;
  torque_peak_nm: number;
  ay_at_torque_peak_g: number;
  skidpad_time_est_s: number;
  points: RampPoint[];
}

export interface StepResult {
  speed_kmh: number;
  steering_wheel_deg: number;
  ay_ss_g: number;
  yaw_rate_ss_deg_s: number;
  yaw_gain: number;
  response_time_s: number;
  peak_time_s: number;
  overshoot_pct: number;
  trace: [number, number][];
}

export interface SweepResult {
  speed_kmh: number;
  torque_at_lock_nm: number;
  torque_half_out_nm: number;
  torque_half_back_nm: number;
  vertical_at_lock_nm: number;
  out: [number, number][];
  back: [number, number][];
}

export interface AnalysisReport {
  ramp: RampResult;
  ramp_high: RampResult;
  steps: StepResult[];
  sweep: SweepResult;
}

/**
 * Comandos Tauri disponíveis (invoke):
 *   get_params()                                   -> VehicleParams
 *   set_params({ params })                         -> void | erro (string pt-BR)
 *   set_inputs({ steeringWheelDeg, targetSpeedKmh })
 *   reset_simulation({ speedKmh? })
 *   set_running({ running })
 *   get_state()                                    -> VehicleState
 *   set_driver({ mode, maneuver? })                -> [x, y][]  (prévia do caminho; [] no manual)
 *   run_analysis({ params, maneuver?, config? })   -> AnalysisReport  (alguns segundos)
 *   save_setup({ name, content })                  -> caminho do .json salvo em Downloads
 *   get_tire_curves({ fz })                        -> [α°, Fy N][][]  (uma curva por Fz)
 *   export_csv()                                   -> caminho do arquivo salvo em Downloads
 *
 * Atenção: o Tauri converte os nomes dos argumentos de snake_case (Rust) para camelCase (JS).
 */
