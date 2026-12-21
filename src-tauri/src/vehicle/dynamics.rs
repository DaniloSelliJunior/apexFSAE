//! Dinâmica plana de 4 rodas, 3 GDL (vx, vy, r) + pose (x, y, ψ) + 2 estados de filtro.
//!
//! ## Equações (referencial do corpo, origem no CG)
//!   m·(v̇x − vy·r) = ΣFx_corpo + F_resistência_x
//!   m·(v̇y + vx·r) = ΣFy_corpo + F_resistência_y
//!   Iz·ṙ          = Σ(x_i·Fy_i − y_i·Fx_i) + ΣMz_i
//! com, para a roda i esterçada de δ_i (forças no referencial da roda → corpo):
//!   Fx_corpo = Fx·cosδ − Fy·sinδ ,   Fy_corpo = Fx·sinδ + Fy·cosδ
//!
//! ## Cinemática de cada roda
//!   v_roda(corpo) = (vx − r·y_i , vy + r·x_i)  →  rotaciona por δ_i  →  (vxw, vyw)
//!   α_i = −atan(vyw / vxw)  (regularizado em baixa velocidade, ver `tires::slip_angle`)
//!
//! ## Transferência de carga quasi-estática
//! Com ax, ay as acelerações medidas no corpo (v̇x − vy·r e v̇y + vx·r):
//!   Longitudinal:  ΔFz_long = m·ax·h/L        (aceleração descarrega a frente)
//!   Lateral:       ΔFz_f = TLLTD·m·ay·h/t_f ,  ΔFz_r = (1−TLLTD)·m·ay·h/t_r
//! O momento de rolagem m·ay·h é dividido entre os eixos por TLLTD, e cada eixo o
//! reage com ΔFz·t. A soma das cargas se mantém m·g.
//!
//! Para evitar a malha algébrica (Fz depende de ay, que depende de Fy, que depende de Fz),
//! ax e ay entram como ESTADOS filtrados (1ª ordem, τ = `load_transfer_tau_s`), o que também
//! representa a resposta finita da suspensão.
//!
//! ## Limitações assumidas
//! - Transferência de carga só pela distribuição de rolagem (TLLTD); altura de roll center,
//!   cambagem, variação de bitola e compliance não entram.
//! - Downforce opcional (`aero_enabled`): soma às cargas, dividida pelo centro de pressão;
//!   sem efeito de altura ao solo nem arfagem.
//! - Diferencial ABERTO: as duas traseiras recebem o mesmo torque, então a força motriz de cada
//!   uma é limitada pela roda que tem menos aderência (a interna, em curva). Sem dinâmica de
//!   rotação da roda: Fx é imposto diretamente, sem razão de escorregamento.
//! - Abaixo de ~2 m/s o modelo de deriva é qualitativo.

use nalgebra::SVector;

use crate::vehicle::params::{VehicleParams, G};
use crate::vehicle::steering::{self, FrontWheelLoad};
use crate::vehicle::tires;

pub const FL: usize = 0;
pub const FR: usize = 1;
pub const RL: usize = 2;
pub const RR: usize = 3;

pub type Vec8 = SVector<f64, 8>;


/// Estado do integrador.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DynState {
    /// Posição no referencial inercial [m].
    pub x: f64,
    pub y: f64,
    /// Guinada [rad].
    pub psi: f64,
    /// Velocidades no corpo [m/s] e taxa de guinada [rad/s].
    pub vx: f64,
    pub vy: f64,
    pub r: f64,
    /// Acelerações do corpo filtradas [m/s²] (alimentam a transferência de carga).
    pub ax: f64,
    pub ay: f64,
}

impl DynState {
    /// Carro em linha reta a `v0` [m/s], na origem, apontando para +x.
    pub fn straight(v0: f64) -> Self {
        Self { x: 0.0, y: 0.0, psi: 0.0, vx: v0, vy: 0.0, r: 0.0, ax: 0.0, ay: 0.0 }
    }
    fn to_vec(self) -> Vec8 {
        Vec8::from_column_slice(&[self.x, self.y, self.psi, self.vx, self.vy, self.r, self.ax, self.ay])
    }
    fn from_vec(v: &Vec8) -> Self {
        Self { x: v[0], y: v[1], psi: v[2], vx: v[3], vy: v[4], r: v[5], ax: v[6], ay: v[7] }
    }
}

/// Entradas de controle (constantes durante um passo).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Inputs {
    /// Ângulo do volante [rad] (+ = esquerda).
    pub steer_sw: f64,
    /// Velocidade-alvo [m/s].
    pub v_target: f64,
}

/// Resultado do cálculo de uma roda.
#[derive(Debug, Clone, Copy, Default)]
pub struct WheelEval {
    /// Carga vertical [N].
    pub fz: f64,
    /// Ângulo de esterço [rad].
    pub delta: f64,
    /// Ângulo de deriva [rad].
    pub alpha: f64,
    /// Força longitudinal / lateral no referencial da roda [N].
    pub fx: f64,
    pub fy: f64,
    /// Momento auto-alinhante [N·m].
    pub mz: f64,
    /// Atrito disponível μ(Fz).
    pub mu: f64,
    /// √(Fx²+Fy²)/(μ·Fz).
    pub utilization: f64,
    /// Trail pneumático [m].
    pub trail: f64,
}

/// Avaliação completa do veículo em um instante.
#[derive(Debug, Clone)]
pub struct Eval {
    pub wheels: [WheelEval; 4],
    /// Força resultante no corpo [N], incluindo arrasto e rolamento.
    pub fx_body: f64,
    pub fy_body: f64,
    /// Momento de guinada resultante [N·m].
    pub mz_body: f64,
    /// Torque que o piloto sente no volante [N·m].
    pub steering_torque: f64,
}

/// Cargas verticais [FL, FR, RL, RR] para acelerações ax, ay (no corpo).
///
/// `v` [m/s] entra só pela downforce (zero com a asa desligada), dividida entre os eixos pelo
/// centro de pressão e igualmente entre as rodas de cada eixo.
pub fn wheel_loads(p: &VehicleParams, ax: f64, ay: f64, v: f64) -> [f64; 4] {
    let m = p.mass();
    let (l, b, a, h) = (p.l(), p.b(), p.a(), p.h_cg());
    let df = p.downforce(v);
    let w_f = m * G * b / l + df * p.aero_cop_front; // carga no eixo dianteiro (estática + aero)
    let w_r = m * G * a / l + df * (1.0 - p.aero_cop_front);
    let d_long = m * ax * h / l; // por eixo; ax > 0 passa carga para trás
    let d_lat_f = p.tlltd_front * m * ay * h / p.tf(); // por roda
    let d_lat_r = (1.0 - p.tlltd_front) * m * ay * h / p.tr();
    // ay > 0 (curva à esquerda) carrega as rodas da direita (externas).
    [
        (w_f / 2.0 - d_long / 2.0 - d_lat_f).max(0.0),
        (w_f / 2.0 - d_long / 2.0 + d_lat_f).max(0.0),
        (w_r / 2.0 + d_long / 2.0 - d_lat_r).max(0.0),
        (w_r / 2.0 + d_long / 2.0 + d_lat_r).max(0.0),
    ]
}

/// Calcula forças, cargas, derivas e esforço no volante para um estado e entradas.
pub fn evaluate(p: &VehicleParams, s: &DynState, u: &Inputs) -> Eval {
    let m = p.mass();
    let (a, b) = (p.a(), p.b());
    let v_mag = (s.vx * s.vx + s.vy * s.vy).sqrt();
    let fz = wheel_loads(p, s.ax, s.ay, v_mag);
    let ang = steering::wheel_angles(p, u.steer_sw);
    let deltas = [ang.fl, ang.fr, 0.0, 0.0];
    let xs = [a, a, -b, -b];
    let ys = [p.tf() / 2.0, -p.tf() / 2.0, p.tr() / 2.0, -p.tr() / 2.0];

    // ---- Resistências (vetoriais, opostas à velocidade) ----
    let k_drag = 0.5 * p.air_density * p.cda() * v_mag;
    let f_roll = p.rolling_resistance * m * G * (v_mag / 0.5).tanh();
    let v_safe = v_mag.max(1e-3);
    let res_x = -k_drag * s.vx - f_roll * s.vx / v_safe;
    let res_y = -k_drag * s.vy - f_roll * s.vy / v_safe;

    // ---- Controle de velocidade: feedforward da resistência + P ----
    let f_res_mag = k_drag * v_mag + f_roll;
    let mut f_cmd = f_res_mag + m * p.speed_kp * (u.v_target - s.vx);
    if f_cmd > 0.0 {
        f_cmd = f_cmd.min(p.power_kw * 1000.0 / s.vx.max(2.0)); // limite de potência
    }
    let fx_cmd = if f_cmd >= 0.0 {
        // Tração traseira, diferencial aberto: torque igual nas duas rodas, então a força de
        // cada uma é limitada pela roda de menor capacidade.
        let lim = |i: usize| {
            let fmax = tires::mu(&p.tire, fz[i]) * fz[i];
            if p.traction_control {
                // Aderência que sobra no círculo de atrito depois da força lateral pura atual.
                let (sd, cd) = deltas[i].sin_cos();
                let vwx = s.vx - s.r * ys[i];
                let vwy = s.vy + s.r * xs[i];
                let alpha = tires::slip_angle(cd * vwx + sd * vwy, -sd * vwx + cd * vwy);
                let u = (tires::fy_pure(&p.tire, fz[i], alpha).abs() / fmax.max(1e-9)).min(1.0);
                p.tc_margin * fmax * (1.0 - u * u).sqrt()
            } else {
                fmax
            }
        };
        let f_wheel = (f_cmd / 2.0).min(lim(RL)).min(lim(RR));
        [0.0, 0.0, f_wheel, f_wheel]
    } else {
        let (ff, fr) = (f_cmd * p.brake_bias_front, f_cmd * (1.0 - p.brake_bias_front));
        [ff / 2.0, ff / 2.0, fr / 2.0, fr / 2.0]
    };

    // ---- Pneus ----
    let mut wheels = [WheelEval::default(); 4];
    let (mut fx_b, mut fy_b, mut mz_b) = (res_x, res_y, 0.0);
    for i in 0..4 {
        let (sd, cd) = deltas[i].sin_cos();
        let vwx = s.vx - s.r * ys[i];
        let vwy = s.vy + s.r * xs[i];
        let vxw = cd * vwx + sd * vwy;
        let vyw = -sd * vwx + cd * vwy;
        let alpha = tires::slip_angle(vxw, vyw);

        let fmax = tires::mu(&p.tire, fz[i]) * fz[i];
        let fx = fx_cmd[i].clamp(-fmax, fmax);
        let t = tires::tire_forces(&p.tire, fz[i], alpha, fx);

        let fxb = fx * cd - t.fy * sd;
        let fyb = fx * sd + t.fy * cd;
        fx_b += fxb;
        fy_b += fyb;
        mz_b += xs[i] * fyb - ys[i] * fxb + t.mz;

        wheels[i] = WheelEval {
            fz: fz[i],
            delta: deltas[i],
            alpha,
            fx,
            fy: t.fy,
            mz: t.mz,
            mu: t.mu,
            utilization: t.utilization,
            trail: t.trail,
        };
    }

    let load = |w: &WheelEval| FrontWheelLoad { fx: w.fx, fy: w.fy, pneumatic_trail: w.trail, fz: w.fz, delta: w.delta };
    let steering_torque = steering::driver_torque(p, u.steer_sw, &load(&wheels[FL]), &load(&wheels[FR]));

    Eval { wheels, fx_body: fx_b, fy_body: fy_b, mz_body: mz_b, steering_torque }
}

/// Derivada do estado.
fn deriv(p: &VehicleParams, s: &DynState, u: &Inputs) -> Vec8 {
    let e = evaluate(p, s, u);
    let m = p.mass();
    let (sp, cp) = s.psi.sin_cos();
    let ax_meas = e.fx_body / m; // = v̇x − vy·r
    let ay_meas = e.fy_body / m; // = v̇y + vx·r
    let tau = p.load_transfer_tau_s;
    Vec8::from_column_slice(&[
        s.vx * cp - s.vy * sp,
        s.vx * sp + s.vy * cp,
        s.r,
        ax_meas + s.vy * s.r,
        ay_meas - s.vx * s.r,
        e.mz_body / p.yaw_inertia_kgm2,
        (ax_meas - s.ax) / tau,
        (ay_meas - s.ay) / tau,
    ])
}

/// Um passo de Runge-Kutta de 4ª ordem com entradas constantes.
pub fn rk4_step(p: &VehicleParams, s: &DynState, u: &Inputs, dt: f64) -> DynState {
    let y0 = s.to_vec();
    let k1 = deriv(p, s, u);
    let k2 = deriv(p, &DynState::from_vec(&(y0 + k1 * (dt / 2.0))), u);
    let k3 = deriv(p, &DynState::from_vec(&(y0 + k2 * (dt / 2.0))), u);
    let k4 = deriv(p, &DynState::from_vec(&(y0 + k3 * dt)), u);
    DynState::from_vec(&(y0 + (k1 + k2 * 2.0 + k3 * 2.0 + k4) * (dt / 6.0)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p() -> VehicleParams {
        VehicleParams::default()
    }

    #[test]
    fn soma_das_cargas_e_o_peso() {
        let q = p();
        for (ax, ay) in [(0.0, 0.0), (5.0, 0.0), (-10.0, 8.0), (3.0, -12.0)] {
            let s: f64 = wheel_loads(&q, ax, ay, 0.0).iter().sum();
            assert!((s - q.mass() * G).abs() < 1e-9, "ax={ax} ay={ay}: {s}");
        }
    }

    #[test]
    fn carga_estatica_bate_com_distribuicao_de_peso() {
        let q = p();
        let f = wheel_loads(&q, 0.0, 0.0, 0.0);
        let frente = f[FL] + f[FR];
        assert!((frente / (q.mass() * G) - 0.48).abs() < 1e-12);
        assert!((f[FL] - f[FR]).abs() < 1e-12);
    }

    #[test]
    fn transferencia_lateral_segue_tlltd() {
        let q = p();
        let ay = 10.0;
        let f = wheel_loads(&q, 0.0, ay, 0.0);
        let m_roll = q.mass() * ay * q.h_cg();
        let d_f = (f[FR] - f[FL]) / 2.0;
        let d_r = (f[RR] - f[RL]) / 2.0;
        // momento de rolagem total reagido pelos dois eixos
        assert!((d_f * q.tf() + d_r * q.tr() - m_roll).abs() < 1e-9);
        // fração absorvida pelo eixo dianteiro = TLLTD
        assert!((d_f * q.tf() / m_roll - q.tlltd_front).abs() < 1e-12);
        assert!(f[FR] > f[FL] && f[RR] > f[RL], "curva à esquerda carrega o lado direito");
    }

    #[test]
    fn aceleracao_descarrega_a_frente() {
        let q = p();
        let f0: f64 = wheel_loads(&q, 0.0, 0.0, 0.0)[FL];
        let f1: f64 = wheel_loads(&q, 5.0, 0.0, 0.0)[FL];
        assert!(f1 < f0);
        let esperado = q.mass() * 5.0 * q.h_cg() / q.l() / 2.0;
        assert!(((f0 - f1) - esperado).abs() < 1e-9);
    }

    #[test]
    fn downforce_cresce_com_v2_e_some_com_a_asa_desligada() {
        let mut q = p();
        let soma = |q: &VehicleParams, v: f64| wheel_loads(q, 0.0, 0.0, v).iter().sum::<f64>();
        assert!((soma(&q, 20.0) - q.mass() * G).abs() < 1e-9, "desligada: só o peso");
        q.aero_enabled = true;
        let (d10, d20) = (soma(&q, 10.0) - q.mass() * G, soma(&q, 20.0) - q.mass() * G);
        assert!((d20 / d10 - 4.0).abs() < 1e-9, "∝ v²");
        assert!((d20 - 0.5 * q.air_density * q.aero_cla_m2 * 400.0).abs() < 1e-9);
        // Divisão pelo centro de pressão.
        let f0 = wheel_loads(&q, 0.0, 0.0, 0.0);
        let f = wheel_loads(&q, 0.0, 0.0, 20.0);
        let frente = (f[FL] + f[FR]) - (f0[FL] + f0[FR]);
        assert!((frente / d20 - q.aero_cop_front).abs() < 1e-9);
    }

    #[test]
    fn reta_sem_esterco_permanece_reta_e_em_velocidade() {
        let q = p();
        let u = Inputs { steer_sw: 0.0, v_target: 12.5 };
        let mut s = DynState::straight(12.5);
        for _ in 0..5000 {
            s = rk4_step(&q, &s, &u, 0.001);
        }
        assert!(s.vy.abs() < 1e-9 && s.r.abs() < 1e-9 && s.y.abs() < 1e-9 && s.psi.abs() < 1e-9);
        assert!((s.vx - 12.5).abs() < 0.01, "vx = {}", s.vx);
        assert!(s.x > 60.0);
    }

    #[test]
    fn convergencia_do_rk4_ao_reduzir_o_passo() {
        let q = p();
        let u = Inputs { steer_sw: 80f64.to_radians(), v_target: 12.0 };
        let run = |dt: f64| {
            let mut s = DynState::straight(12.0);
            let n = (1.0 / dt).round() as usize;
            for _ in 0..n {
                s = rk4_step(&q, &s, &u, dt);
            }
            s
        };
        let (a, b, c) = (run(0.004), run(0.002), run(0.001));
        let e1 = (a.r - c.r).abs();
        let e2 = (b.r - c.r).abs();
        assert!(e2 < e1 || e1 < 1e-9, "erro deve cair com dt: {e1:e} -> {e2:e}");
        assert!((b.r - c.r).abs() < 1e-5, "dt=2ms vs 1ms: {}", (b.r - c.r).abs());
    }

    #[test]
    fn espelhamento_esquerda_direita() {
        let q = p();
        let sim = |sw: f64| {
            let u = Inputs { steer_sw: sw, v_target: 12.0 };
            let mut s = DynState::straight(12.0);
            for _ in 0..3000 {
                s = rk4_step(&q, &s, &u, 0.001);
            }
            s
        };
        let l = sim(70f64.to_radians());
        let r = sim(-70f64.to_radians());
        assert!((l.r + r.r).abs() < 1e-9);
        assert!((l.vy + r.vy).abs() < 1e-9);
        assert!((l.y + r.y).abs() < 1e-7);
        assert!((l.vx - r.vx).abs() < 1e-9);
    }
}
