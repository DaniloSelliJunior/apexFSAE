//! Etapa 5 — análise automática de um setup por manobras padronizadas.
//!
//! As métricas são as que a literatura usa para comparar setups (Milliken, *Race Car Vehicle
//! Dynamics*, cap. 5–6; Gillespie, cap. 6), medidas no simulador SEM intervenção do usuário, para
//! que dois setups sejam comparados exatamente nas mesmas condições.
//!
//! ## Rampa de esterço a velocidade constante (ISO 4138, método de velocidade constante)
//! O volante sobe devagar (quase-estático) com a velocidade-alvo fixa. Do trecho linear
//! (0,1 g ≤ ay ≤ 0,5 g) saem as inclinações:
//!   - gradiente de subesterço  K = dδ/day − L·g/v²   [graus de roda / g]
//!     (K > 0 subesterço, K = 0 neutro, K < 0 sobresterço)
//!   - gradiente de torque no volante  dT/day   [N·m / g]  (sensação de "peso" da direção)
//!   - gradiente de deriva do corpo  dβ/day     [graus / g]
//!
//! e do trecho todo: ay máximo, volante e velocidade nesse ponto, pico de torque e a ay em que
//! ele ocorre (depois dele o volante "alivia": o piloto sente o limite chegando).
//!
//! ## Degrau de esterço (ISO 7401)
//! Em linha reta, o volante vai a uma amplitude que dá ~0,4 g em regime (linear), na taxa de
//! giro de volante do setup. Tempos medidos a partir de 50% do curso do volante:
//!   - tempo de resposta: até a taxa de guinada atingir 90% do regime
//!   - tempo de pico e sobressinal (overshoot) da taxa de guinada
//!   - ganho de guinada em regime r/δ_volante
//!
//! ## Limites
//! Valem as limitações do modelo (sem câmber, sem relaxação do pneu, pneu não calibrado): os
//! números servem para COMPARAR setups, não como previsão absoluta.

use serde::{Deserialize, Serialize};

use crate::sim::{Simulator, DT};
use crate::vehicle::dynamics::{FL, FR};
use crate::vehicle::params::{ManeuverParams, VehicleParams, G};

/// Configuração das manobras.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct AnalysisConfig {
    /// Velocidade da rampa de esterço [km/h].
    pub ramp_speed_kmh: f64,
    /// Taxa de subida do volante na rampa [graus/s] (lento ⇒ quase-estático).
    pub ramp_rate_deg_s: f64,
    /// Velocidades dos degraus de esterço [km/h].
    pub step_speeds_kmh: Vec<f64>,
    /// Aceleração lateral alvo do degrau em regime [g] (deve ficar no trecho linear).
    pub step_ay_g: f64,
}

impl Default for AnalysisConfig {
    fn default() -> Self {
        Self { ramp_speed_kmh: 40.0, ramp_rate_deg_s: 4.0, step_speeds_kmh: vec![30.0, 50.0, 70.0], step_ay_g: 0.4 }
    }
}

impl AnalysisConfig {
    pub fn validate(&self) -> Result<(), String> {
        if !(10.0..=140.0).contains(&self.ramp_speed_kmh) {
            return Err(format!("velocidade da rampa = {} km/h fora de [10, 140]", self.ramp_speed_kmh));
        }
        if !(0.5..=30.0).contains(&self.ramp_rate_deg_s) {
            return Err(format!("taxa da rampa = {} °/s fora de [0,5, 30]", self.ramp_rate_deg_s));
        }
        if self.step_speeds_kmh.is_empty() || self.step_speeds_kmh.len() > 6 {
            return Err("informe de 1 a 6 velocidades de degrau".into());
        }
        if self.step_speeds_kmh.iter().any(|v| !(10.0..=140.0).contains(v)) {
            return Err("velocidades de degrau devem ficar em [10, 140] km/h".into());
        }
        if !(0.1..=0.8).contains(&self.step_ay_g) {
            return Err(format!("ay do degrau = {} g fora de [0,1, 0,8]", self.step_ay_g));
        }
        Ok(())
    }
}

/// Um ponto da curva de dirigibilidade (amostrado na rampa).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct RampPoint {
    pub ay_g: f64,
    pub steering_wheel_deg: f64,
    /// Ângulo médio das rodas dianteiras [graus].
    pub delta_deg: f64,
    pub steering_torque_nm: f64,
    pub body_slip_deg: f64,
    pub speed_kmh: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct RampResult {
    pub speed_kmh: f64,
    /// Gradiente de subesterço [graus de roda / g] (> 0 subesterço).
    pub understeer_gradient_deg_g: f64,
    /// O mesmo no volante [graus de volante / g].
    pub understeer_gradient_sw_deg_g: f64,
    /// dT/day no trecho linear [N·m / g].
    pub torque_gradient_nm_g: f64,
    /// dβ/day no trecho linear [graus / g].
    pub body_slip_gradient_deg_g: f64,
    pub ay_max_g: f64,
    pub sw_at_ay_max_deg: f64,
    pub speed_at_ay_max_kmh: f64,
    pub torque_peak_nm: f64,
    pub ay_at_torque_peak_g: f64,
    /// Tempo de volta estimado no Skidpad, em regime permanente com o ay máximo [s].
    pub skidpad_time_est_s: f64,
    pub points: Vec<RampPoint>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StepResult {
    pub speed_kmh: f64,
    pub steering_wheel_deg: f64,
    pub ay_ss_g: f64,
    pub yaw_rate_ss_deg_s: f64,
    /// Ganho de guinada em regime [(°/s) por grau de volante].
    pub yaw_gain: f64,
    /// Tempo de resposta (50% do volante → 90% da guinada em regime) [s].
    pub response_time_s: f64,
    /// Tempo até o pico de guinada (a partir de 50% do volante) [s].
    pub peak_time_s: f64,
    /// Sobressinal da taxa de guinada [%].
    pub overshoot_pct: f64,
    /// Série temporal da taxa de guinada normalizada pelo regime ([t em s, r/r_ss]).
    pub trace: Vec<[f64; 2]>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Report {
    pub ramp: RampResult,
    pub steps: Vec<StepResult>,
}

/// Inclinação por mínimos quadrados de y(x).
fn slope(xy: &[(f64, f64)]) -> f64 {
    let n = xy.len() as f64;
    if n < 2.0 {
        return f64::NAN;
    }
    let (sx, sy, sxx, sxy) = xy.iter().fold((0.0, 0.0, 0.0, 0.0), |a, (x, y)| (a.0 + x, a.1 + y, a.2 + x * x, a.3 + x * y));
    let den = n * sxx - sx * sx;
    if den.abs() < 1e-12 {
        f64::NAN
    } else {
        (n * sxy - sx * sy) / den
    }
}

/// Rampa de esterço a velocidade constante (para à esquerda; o modelo é simétrico).
pub fn steer_ramp(p: &VehicleParams, m: &ManeuverParams, cfg: &AnalysisConfig) -> RampResult {
    let v = cfg.ramp_speed_kmh / 3.6;
    let mut sim = Simulator::new(p.clone(), v);
    sim.set_inputs(0.0, cfg.ramp_speed_kmh);
    let lock = p.steering_lock_deg;
    let t_end = lock / cfg.ramp_rate_deg_s + 2.0;
    let sample_every = ((0.25 / cfg.ramp_rate_deg_s) / DT).round().max(1.0) as usize; // a cada 0,25° de volante

    let mut pts = Vec::new();
    let mut best_ay = f64::MIN;
    let n_steps = (t_end / DT) as usize;
    for i in 0..n_steps {
        let sw = (i as f64 * DT * cfg.ramp_rate_deg_s).min(lock);
        sim.set_inputs(sw, cfg.ramp_speed_kmh);
        sim.step(DT);
        if i % sample_every == 0 {
            let s = sim.snapshot();
            let pt = RampPoint {
                ay_g: s.ay_g,
                steering_wheel_deg: s.steering_wheel_deg,
                delta_deg: 0.5 * (s.wheels[FL].delta_deg + s.wheels[FR].delta_deg),
                steering_torque_nm: s.steering_torque_nm,
                body_slip_deg: s.body_slip_deg,
                speed_kmh: s.speed_kmh,
            };
            best_ay = best_ay.max(pt.ay_g);
            pts.push(pt);
            // Passou do limite com folga: o resto da rampa não acrescenta informação.
            if pt.ay_g < 0.85 * best_ay && best_ay > 0.3 {
                break;
            }
        }
    }

    // Trecho linear. A cinemática usa a velocidade MEDIDA em cada ponto (L/R = L·ay/v²).
    let l = p.l();
    let lin: Vec<&RampPoint> = pts.iter().filter(|q| q.ay_g > 0.1 && q.ay_g < 0.5).collect();
    let k_pts: Vec<(f64, f64)> = lin
        .iter()
        .map(|q| {
            let vq = (q.speed_kmh / 3.6).max(1.0);
            let kin = (l * q.ay_g * G / (vq * vq)).to_degrees();
            (q.ay_g, q.delta_deg - kin)
        })
        .collect();
    let k = slope(&k_pts);
    let tq = slope(&lin.iter().map(|q| (q.ay_g, q.steering_torque_nm)).collect::<Vec<_>>());
    let beta = slope(&lin.iter().map(|q| (q.ay_g, q.body_slip_deg)).collect::<Vec<_>>());

    let at_max = pts.iter().copied().fold(None::<RampPoint>, |b, q| match b {
        Some(b) if b.ay_g >= q.ay_g => Some(b),
        _ => Some(q),
    });
    let at_tq = pts.iter().copied().fold(None::<RampPoint>, |b, q| match b {
        Some(b) if b.steering_torque_nm >= q.steering_torque_nm => Some(b),
        _ => Some(q),
    });
    let (ay_max, sw_max, v_max) = at_max.map_or((0.0, 0.0, 0.0), |q| (q.ay_g, q.steering_wheel_deg, q.speed_kmh));
    let r = m.skidpad_radius_m;
    let skid = if ay_max > 0.05 {
        2.0 * std::f64::consts::PI * r / (ay_max * G * r).sqrt()
    } else {
        f64::NAN
    };

    // Downsample para a UI (≤ 300 pontos).
    let stride = pts.len().div_ceil(300).max(1);
    let points: Vec<RampPoint> = pts.iter().step_by(stride).copied().collect();

    RampResult {
        speed_kmh: cfg.ramp_speed_kmh,
        understeer_gradient_deg_g: k,
        understeer_gradient_sw_deg_g: k * p.steering_ratio,
        torque_gradient_nm_g: tq,
        body_slip_gradient_deg_g: beta,
        ay_max_g: ay_max,
        sw_at_ay_max_deg: sw_max,
        speed_at_ay_max_kmh: v_max,
        torque_peak_nm: at_tq.map_or(0.0, |q| q.steering_torque_nm),
        ay_at_torque_peak_g: at_tq.map_or(0.0, |q| q.ay_g),
        skidpad_time_est_s: skid,
        points,
    }
}

/// Volante [graus] que dá `ay_g` em regime na velocidade dada.
///
/// Chute inicial pelo modelo linear com o K medido na rampa (δ = L·ay/v² + K·ay), refinado
/// pelo método da secante sobre o regime simulado (3–4 simulações curtas em vez de ~20).
fn steer_for_ay(p: &VehicleParams, kmh: f64, ay_g: f64, k_deg_g: f64) -> f64 {
    let v = kmh / 3.6;
    let mut q = p.clone();
    q.steer_rate_limit_deg_s = 5000.0; // chega ao regime rápido
    let settle = |sw: f64| {
        let mut sim = Simulator::new(q.clone(), v);
        sim.set_inputs(sw, kmh);
        for _ in 0..2500 {
            sim.step(DT);
        }
        sim.snapshot().ay_g - ay_g
    };
    let k = if k_deg_g.is_finite() { k_deg_g } else { 0.0 };
    let guess = ((p.l() * ay_g * G / (v * v)).to_degrees() + k * ay_g) * p.steering_ratio;
    let lock = p.steering_lock_deg;
    let (mut x0, mut x1) = (guess.clamp(0.5, lock), (guess * 1.1).clamp(0.5, lock));
    let (mut f0, mut f1) = (settle(x0), settle(x1));
    for _ in 0..6 {
        if f1.abs() < 0.002 || (f1 - f0).abs() < 1e-9 {
            break;
        }
        let x2 = (x1 - f1 * (x1 - x0) / (f1 - f0)).clamp(0.5, lock);
        x0 = x1;
        f0 = f1;
        x1 = x2;
        f1 = settle(x1);
    }
    x1
}

/// Degrau de esterço ISO 7401 na velocidade dada.
pub fn step_steer(p: &VehicleParams, kmh: f64, ay_target_g: f64, k_deg_g: f64) -> StepResult {
    let sw = steer_for_ay(p, kmh, ay_target_g, k_deg_g);
    let mut sim = Simulator::new(p.clone(), kmh / 3.6);
    sim.set_inputs(0.0, kmh);
    for _ in 0..200 {
        sim.step(DT); // estabiliza em reta
    }
    let t0 = sim.time();
    sim.set_inputs(sw, kmh);
    let mut trace: Vec<(f64, f64, f64)> = Vec::new(); // (t, volante, r)
    for _ in 0..4000 {
        sim.step(DT);
        let s = sim.snapshot();
        trace.push((sim.time() - t0, s.steering_wheel_deg, s.yaw_rate_deg_s));
    }
    let tail = &trace[trace.len() - 500..];
    let r_ss = tail.iter().map(|x| x.2).sum::<f64>() / tail.len() as f64;
    let ay_ss = sim.snapshot().ay_g;
    let t50 = trace.iter().find(|x| x.1 >= 0.5 * sw).map_or(0.0, |x| x.0);
    let t90 = trace.iter().find(|x| x.2 >= 0.9 * r_ss).map_or(f64::NAN, |x| x.0);
    let peak = trace.iter().fold((0.0, f64::MIN), |b, x| if x.2 > b.1 { (x.0, x.2) } else { b });
    let norm = if r_ss.abs() > 1e-9 { r_ss } else { 1.0 };
    let stride = 8; // 8 ms
    StepResult {
        speed_kmh: kmh,
        steering_wheel_deg: sw,
        ay_ss_g: ay_ss,
        yaw_rate_ss_deg_s: r_ss,
        yaw_gain: if sw > 1e-9 { r_ss / sw } else { 0.0 },
        response_time_s: t90 - t50,
        peak_time_s: peak.0 - t50,
        overshoot_pct: ((peak.1 / r_ss - 1.0) * 100.0).max(0.0),
        trace: trace.iter().step_by(stride).filter(|x| x.0 <= 0.8).map(|x| [x.0, x.2 / norm]).collect(),
    }
}

/// Bateria completa: rampa + degraus.
pub fn analyze(p: &VehicleParams, m: &ManeuverParams, cfg: &AnalysisConfig) -> Result<Report, String> {
    p.validate()?;
    m.validate()?;
    cfg.validate()?;
    let ramp = steer_ramp(p, m, cfg);
    let k = ramp.understeer_gradient_deg_g;
    let steps = cfg.step_speeds_kmh.iter().map(|&v| step_steer(p, v, cfg.step_ay_g, k)).collect();
    Ok(Report { ramp, steps })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vehicle::tires;

    fn quick() -> AnalysisConfig {
        AnalysisConfig { ramp_rate_deg_s: 6.0, step_speeds_kmh: vec![50.0], ..Default::default() }
    }

    /// K da rampa deve bater com o modelo de bicicleta linear (com Mz) nas cargas estáticas.
    #[test]
    fn gradiente_de_subesterco_bate_com_a_teoria_linear() {
        let p = VehicleParams::default();
        let r = steer_ramp(&p, &ManeuverParams::default(), &quick());
        let (m, l, a, b) = (p.mass(), p.l(), p.a(), p.b());
        let cf = 2.0 * tires::cornering_stiffness(&p.tire, m * G * b / l / 2.0);
        let cr = 2.0 * tires::cornering_stiffness(&p.tire, m * G * a / l / 2.0);
        let tp = p.tire.pneumatic_trail0_mm * 1e-3;
        let k_teoria = (m / l * (b / cf - a / cr) + m * tp / l * (1.0 / cf + 1.0 / cr)) * G; // rad/g
        let k_teoria = k_teoria.to_degrees();
        println!("K sim={:.3}°/g  linear={k_teoria:.3}°/g", r.understeer_gradient_deg_g);
        // A sensibilidade à carga (transferência lateral) aumenta K em relação ao linear puro.
        assert!(r.understeer_gradient_deg_g > k_teoria - 0.05);
        assert!(r.understeer_gradient_deg_g < k_teoria + 0.4);
        assert!(r.ay_max_g > 1.0 && r.ay_max_g < 1.7, "ay máx {}", r.ay_max_g);
        assert!(r.torque_peak_nm > 0.0 && r.ay_at_torque_peak_g < r.ay_max_g + 1e-9);
        assert!(r.points.len() > 20 && r.points.len() <= 301);
    }

    #[test]
    fn mais_peso_na_frente_da_mais_subesterco() {
        let cfg = quick();
        let mp = ManeuverParams::default();
        let mut a = VehicleParams::default();
        a.front_weight_dist = 0.44;
        let mut b = VehicleParams::default();
        b.front_weight_dist = 0.54;
        let (ka, kb) = (steer_ramp(&a, &mp, &cfg).understeer_gradient_deg_g, steer_ramp(&b, &mp, &cfg).understeer_gradient_deg_g);
        println!("44%: K={ka:.3}  54%: K={kb:.3}");
        assert!(kb > ka);
    }

    #[test]
    fn degrau_atinge_o_ay_pedido_e_tem_tempos_coerentes() {
        let p = VehicleParams::default();
        let s = step_steer(&p, 50.0, 0.4, 0.15);
        println!("{s:?}", s = (s.steering_wheel_deg, s.ay_ss_g, s.response_time_s, s.peak_time_s, s.overshoot_pct, s.yaw_gain));
        assert!((s.ay_ss_g - 0.4).abs() < 0.02, "ay = {}", s.ay_ss_g);
        assert!(s.response_time_s > 0.0 && s.response_time_s < 0.5);
        assert!(s.peak_time_s >= s.response_time_s - 1e-9);
        assert!(s.overshoot_pct >= 0.0 && s.overshoot_pct < 50.0);
        // Ganho em regime coerente: r = ay/v.
        let r_kin = (0.4 * G / (50.0 / 3.6)).to_degrees();
        assert!((s.yaw_rate_ss_deg_s / r_kin - 1.0).abs() < 0.06);
    }

    #[test]
    fn config_invalida_e_rejeitada() {
        let p = VehicleParams::default();
        let mp = ManeuverParams::default();
        let cfg = AnalysisConfig { step_speeds_kmh: vec![], ..Default::default() };
        assert!(analyze(&p, &mp, &cfg).is_err());
        let cfg = AnalysisConfig { step_ay_g: 1.5, ..Default::default() };
        assert!(analyze(&p, &mp, &cfg).is_err());
    }
}
