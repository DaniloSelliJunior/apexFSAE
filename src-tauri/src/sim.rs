//! Simulador: integra a dinâmica em passos fixos e produz o `VehicleState` de telemetria.
//! Sem dependência de Tauri, portanto testável em `cargo test --no-default-features`.

use serde::{Deserialize, Serialize};

use crate::controllers::driver::{Driver, DriverOut, Path};
use crate::vehicle::dynamics::{self, DynState, Inputs, FL, FR, RL, RR};
use crate::vehicle::steering::{self, FrontWheelLoad};
use crate::vehicle::params::{ManeuverParams, VehicleParams, G};
use crate::vehicle::tires;

/// Passo de integração fixo [s] (1000 Hz).
pub const DT: f64 = 0.001;
/// Abaixo desta velocidade de giro do volante [graus/s] o atrito da cremalheira é suavizado
/// (tanh): evita o salto de ±atrito em volante parado, onde o atrito real é indeterminado.
const FRICTION_SMOOTH_DEG_S: f64 = 5.0;

/// Telemetria de uma roda.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct WheelState {
    pub fz_n: f64,
    pub fx_n: f64,
    pub fy_n: f64,
    pub alpha_deg: f64,
    pub delta_deg: f64,
    pub mu: f64,
    /// Uso do atrito √(Fx²+Fy²)/(μFz). Cai depois do pico, então NÃO use sozinho para detectar
    /// saturação — prefira `saturation`.
    pub utilization: f64,
    /// |α|/α_pico: 1 = no pico da curva Fy×α, > 1 = pneu escorregando. Use para colorir o
    /// vetor de força (verde → amarelo em ~0,8 → vermelho em ≥ 1).
    pub saturation: f64,
    pub pneumatic_trail_mm: f64,
}

/// Estado completo emitido ao frontend. Espelhado em `src/types/telemetry.ts`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct VehicleState {
    /// Tempo de simulação [s].
    pub t: f64,
    /// Pose no referencial inercial: x, y [m], guinada [graus].
    pub x: f64,
    pub y: f64,
    pub yaw_deg: f64,
    /// Velocidades no corpo [m/s].
    pub vx: f64,
    pub vy: f64,
    pub speed_kmh: f64,
    pub yaw_rate_deg_s: f64,
    /// Acelerações do corpo [g] (filtradas, as mesmas que geram a transferência de carga).
    pub ax_g: f64,
    pub ay_g: f64,
    /// Ângulo de deriva do corpo β = atan(vy/vx) [graus].
    pub body_slip_deg: f64,
    /// Volante aplicado [graus] (já com limite de batente e de taxa).
    pub steering_wheel_deg: f64,
    /// Torque que o piloto sente no volante [N·m] (inclui o atrito da cremalheira).
    pub steering_torque_nm: f64,
    /// Parcela do torque que vem das cargas verticais (KPI + caster) [N·m].
    pub steering_torque_vertical_nm: f64,
    /// Velocidade de giro do volante [graus/s].
    pub steering_rate_deg_s: f64,
    /// Downforce total [N] (0 sem asa).
    pub downforce_n: f64,
    /// Rodas na ordem [FL, FR, RL, RR].
    pub wheels: [WheelState; 4],
    pub target_speed_kmh: f64,
    /// `true` quando o piloto virtual (Pure Pursuit) está dirigindo.
    pub driver_active: bool,
    /// Erro lateral ao caminho de referência [m] (+ = à esquerda). 0 no modo manual.
    pub cross_track_m: f64,
    /// Ponto de lookahead do piloto [m]; `null` no modo manual.
    pub lookahead: Option<[f64; 2]>,
}

pub struct Simulator {
    params: VehicleParams,
    state: DynState,
    time: f64,
    steer_cmd: f64,     // [rad] comando do usuário
    steer_applied: f64, // [rad] após limite de taxa e batente
    steer_rate: f64,    // [rad/s] do último passo
    v_target: f64,      // [m/s]
    driver: Option<Driver>,
    driver_out: Option<DriverOut>,
}

impl Simulator {
    pub fn new(params: VehicleParams, v0: f64) -> Self {
        Self {
            params,
            state: DynState::straight(v0),
            time: 0.0,
            steer_cmd: 0.0,
            steer_applied: 0.0,
            steer_rate: 0.0,
            v_target: v0,
            driver: None,
            driver_out: None,
        }
    }

    pub fn params(&self) -> &VehicleParams {
        &self.params
    }

    /// Troca o setup em tempo real (mantém o estado dinâmico). Rejeita valores inválidos.
    pub fn set_params(&mut self, params: VehicleParams) -> Result<(), String> {
        params.validate()?;
        self.params = params;
        Ok(())
    }

    /// Volta à origem, em linha reta, à velocidade `v0` [m/s], com volante centrado.
    pub fn reset(&mut self, v0: f64) {
        self.state = DynState::straight(v0);
        self.time = 0.0;
        self.steer_cmd = 0.0;
        self.steer_applied = 0.0;
        self.steer_rate = 0.0;
        self.v_target = v0;
        if let Some(d) = self.driver.as_mut() {
            d.reset();
        }
        self.driver_out = None;
    }

    /// Escolhe quem dirige: `"manual"`, `"skidpad"` ou `"slalom"`, com a geometria das provas.
    /// Devolve a prévia do caminho de referência (vazia no manual) para a UI desenhar.
    /// Não reposiciona o carro.
    pub fn set_driver(&mut self, mode: &str, m: &ManeuverParams) -> Result<Vec<[f64; 2]>, String> {
        m.validate()?;
        let path = match mode {
            "manual" => {
                self.driver = None;
                self.driver_out = None;
                return Ok(Vec::new());
            }
            "skidpad" => Path::skidpad(m.skidpad_radius_m),
            "slalom" => Path::slalom(m.slalom_spacing_m, m.slalom_cones, m.slalom_amp_m),
            outro => return Err(format!("modo de piloto desconhecido: {outro}")),
        };
        let preview = path.preview(400);
        self.driver = Some(Driver::new(path));
        Ok(preview)
    }

    /// Entradas do usuário: volante [graus] e velocidade-alvo [km/h].
    pub fn set_inputs(&mut self, steering_wheel_deg: f64, target_speed_kmh: f64) {
        if steering_wheel_deg.is_finite() {
            self.steer_cmd = steering_wheel_deg.to_radians();
        }
        if target_speed_kmh.is_finite() {
            self.v_target = (target_speed_kmh / 3.6).clamp(0.0, 40.0);
        }
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    /// Avança `dt` segundos.
    pub fn step(&mut self, dt: f64) {
        // Piloto virtual: sobrescreve o volante comandado a cada passo.
        if let Some(d) = self.driver.as_mut() {
            let out = d.steer(&self.params, &self.state);
            self.steer_cmd = out.steer_sw;
            self.driver_out = Some(out);
        }
        // Batente e limite de taxa do volante.
        let target = self.steer_cmd.clamp(-self.params.lock_rad(), self.params.lock_rad());
        let max_d = self.params.steer_rate_limit_deg_s.to_radians() * dt;
        let d_sw = (target - self.steer_applied).clamp(-max_d, max_d);
        self.steer_applied += d_sw;
        self.steer_rate = d_sw / dt;

        let u = Inputs { steer_sw: self.steer_applied, v_target: self.v_target };
        self.state = dynamics::rk4_step(&self.params, &self.state, &u, dt);
        // Mantém ψ em (−π, π] para não perder precisão em simulações longas.
        let pi = std::f64::consts::PI;
        self.state.psi = (self.state.psi + pi).rem_euclid(2.0 * pi) - pi;
        self.time += dt;
    }

    /// Foto do estado atual para telemetria.
    pub fn snapshot(&self) -> VehicleState {
        let s = &self.state;
        let u = Inputs { steer_sw: self.steer_applied, v_target: self.v_target };
        let e = dynamics::evaluate(&self.params, s, &u);
        let w = |i: usize| {
            let k = &e.wheels[i];
            WheelState {
                fz_n: k.fz,
                fx_n: k.fx,
                fy_n: k.fy,
                alpha_deg: k.alpha.to_degrees(),
                delta_deg: k.delta.to_degrees(),
                mu: k.mu,
                utilization: k.utilization,
                // calculado só aqui (60 Hz), não no integrador (1 kHz × 4 estágios)
                saturation: tires::slip_saturation(&self.params.tire, k.fz, k.alpha),
                pneumatic_trail_mm: k.trail * 1e3,
            }
        };
        // Atrito da cremalheira: contra o giro do volante (o piloto precisa vencê-lo).
        let w0 = FRICTION_SMOOTH_DEG_S.to_radians();
        let friction = self.params.rack_friction_nm * (self.steer_rate / w0).tanh();
        let front = |i: usize| FrontWheelLoad {
            fx: e.wheels[i].fx,
            fy: e.wheels[i].fy,
            pneumatic_trail: e.wheels[i].trail,
            fz: e.wheels[i].fz,
            delta: e.wheels[i].delta,
        };
        let vertical = steering::vertical_load_torque(&self.params, self.steer_applied, &front(FL), &front(FR));
        let speed = (s.vx * s.vx + s.vy * s.vy).sqrt();
        VehicleState {
            t: self.time,
            x: s.x,
            y: s.y,
            yaw_deg: s.psi.to_degrees(),
            vx: s.vx,
            vy: s.vy,
            speed_kmh: speed * 3.6,
            yaw_rate_deg_s: s.r.to_degrees(),
            ax_g: s.ax / G,
            ay_g: s.ay / G,
            body_slip_deg: s.vy.atan2(s.vx.abs().max(0.5)).to_degrees(),
            steering_wheel_deg: self.steer_applied.to_degrees(),
            steering_torque_nm: e.steering_torque + friction,
            steering_torque_vertical_nm: vertical,
            steering_rate_deg_s: self.steer_rate.to_degrees(),
            downforce_n: self.params.downforce(speed),
            wheels: [w(FL), w(FR), w(RL), w(RR)],
            target_speed_kmh: self.v_target * 3.6,
            driver_active: self.driver.is_some(),
            cross_track_m: self.driver_out.map_or(0.0, |o| o.cross_track),
            lookahead: self.driver_out.map(|o| o.lookahead),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn batente_e_limite_de_taxa_do_volante() {
        let mut sim = Simulator::new(VehicleParams::default(), 10.0);
        sim.set_inputs(500.0, 36.0); // pede muito além do batente
        sim.step(DT);
        // 900°/s · 1 ms = 0.9° no primeiro passo
        assert!((sim.snapshot().steering_wheel_deg - 0.9).abs() < 1e-9);
        for _ in 0..2000 {
            sim.step(DT);
        }
        assert!((sim.snapshot().steering_wheel_deg - 135.0).abs() < 1e-9, "trava no batente");
    }

    #[test]
    fn set_params_rejeita_invalido_e_mantem_o_antigo() {
        let mut sim = Simulator::new(VehicleParams::default(), 10.0);
        let mut ruim = VehicleParams::default();
        ruim.mass_kg = 0.0;
        assert!(sim.set_params(ruim).is_err());
        assert_eq!(sim.params().mass_kg, 270.0);
    }

    #[test]
    fn snapshot_serializa_em_json() {
        let sim = Simulator::new(VehicleParams::default(), 10.0);
        let json = serde_json::to_string(&sim.snapshot()).unwrap();
        assert!(json.contains("\"steering_torque_nm\""));
        let volta: VehicleState = serde_json::from_str(&json).unwrap();
        assert_eq!(volta.wheels.len(), 4);
    }

    /// Com atrito, girar o volante para fora exige mais torque que voltar, na mesma posição:
    /// a diferença é 2 × atrito.
    #[test]
    fn atrito_da_cremalheira_gera_histerese() {
        // Mesma manobra (0 → 120° → 0 a 60°/s) com e sem atrito; mede o torque a 60° na ida e na
        // volta. A dinâmica do carro também difere entre ida e volta, então se compara a
        // DIFERENÇA ida − volta com e sem atrito: o acréscimo deve ser 2 × atrito.
        let laço = |atrito: f64| {
            let mut p = VehicleParams::default();
            p.rack_friction_nm = atrito;
            let mut sim = Simulator::new(p, 3.0);
            let (mut ida, mut volta) = (f64::NAN, f64::NAN);
            for i in 0..4200 {
                let t = i as f64 * DT;
                let sw = if t < 2.0 { 60.0 * t } else { (120.0 - 60.0 * (t - 2.0)).max(0.0) };
                sim.set_inputs(sw, 10.8);
                sim.step(DT);
                let s = sim.snapshot();
                if (s.steering_wheel_deg - 60.0).abs() < 0.04 {
                    if s.steering_rate_deg_s > 0.0 {
                        ida = s.steering_torque_nm;
                    } else if s.steering_rate_deg_s < 0.0 {
                        volta = s.steering_torque_nm;
                    }
                }
            }
            ida - volta
        };
        let (sem, com) = (laço(0.0), laço(1.5));
        println!("ida − volta: sem atrito {sem:.3}, com 1,5 N·m {com:.3}");
        assert!(((com - sem) - 3.0).abs() < 1e-6, "acréscimo {:.4}", com - sem);
    }

    #[test]
    fn sem_atrito_e_sem_asa_as_leituras_novas_sao_coerentes() {
        let mut sim = Simulator::new(VehicleParams::default(), 10.0);
        sim.set_inputs(60.0, 36.0);
        for _ in 0..3000 {
            sim.step(DT);
        }
        let s = sim.snapshot();
        assert_eq!(s.downforce_n, 0.0);
        assert!(s.steering_rate_deg_s.abs() < 1e-9, "volante parado");
        assert!(s.steering_torque_vertical_nm > 0.0, "KPI + caster centralizam");
        assert!(s.steering_torque_vertical_nm < s.steering_torque_nm);
    }

    #[test]
    fn reset_zera_tudo() {
        let mut sim = Simulator::new(VehicleParams::default(), 10.0);
        sim.set_inputs(90.0, 40.0);
        for _ in 0..500 {
            sim.step(DT);
        }
        sim.reset(8.0);
        let s = sim.snapshot();
        assert_eq!((s.t, s.x, s.y, s.vx, s.steering_wheel_deg), (0.0, 0.0, 0.0, 8.0, 0.0));
    }
}
