//! Cinemática de direção (cremalheira + Ackermann) e esforço no volante.
//!
//! Funções puras: entram o ângulo do volante e o setup, saem ângulos de roda e torque.
//!
//! ## Cinemática
//! 1. O volante é limitado ao batente e convertido em ângulo MÉDIO de roda: δm = δsw / SR.
//! 2. Geometria de Ackermann ideal (centro de curva sobre o eixo traseiro):
//!        cot(δ_ext) − cot(δ_int) = t_f / L
//!    Dado δm = (δ_int + δ_ext)/2, resolve-se a diferença ideal d* = δ_int − δ_ext.
//! 3. O setup real aplica uma fração dela: d = (Ackermann%/100)·d*, mantendo a média δm:
//!        δ_int = δm + d/2,   δ_ext = δm − d/2
//!    (0% = paralelo, 100% = ideal, negativo = anti-Ackermann). É NÃO-linear em δm porque d* ∝ δm².
//!
//! ## Esforço no volante (trabalho virtual)
//! Para cada roda dianteira o momento em torno do pino mestre é
//!     M_i = −(t_mec + t_pneu,i)·Fy_i − y_scrub,i·Fx_i
//! (Fy, Fx no referencial da roda; y_scrub = +scrub na roda esquerda, −scrub na direita.)
//! Pelo princípio dos trabalhos virtuais, o torque que o piloto sente é
//!     T_sw = −Σ M_i · dδ_i/dδ_sw
//! A derivada dδ_i/dδ_sw é calculada numericamente, então o efeito do Ackermann na relação
//! volante→roda de cada lado já está incluído. Atrito da cremalheira e inclinação do pino
//! mestre (KPI/jacking) NÃO são modelados.

use crate::vehicle::params::VehicleParams;

/// Ângulos de esterço das rodas dianteiras [rad] (positivo = esquerda).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteerAngles {
    pub fl: f64,
    pub fr: f64,
}

/// Esforços de uma roda dianteira no referencial da roda.
#[derive(Debug, Clone, Copy, Default)]
pub struct FrontWheelLoad {
    /// Força longitudinal [N] (frenagem negativa).
    pub fx: f64,
    /// Força lateral [N].
    pub fy: f64,
    /// Trail pneumático instantâneo [m].
    pub pneumatic_trail: f64,
}

/// Limita o volante ao batente configurado.
pub fn clamp_steering_wheel(p: &VehicleParams, delta_sw: f64) -> f64 {
    delta_sw.clamp(-p.lock_rad(), p.lock_rad())
}

/// Diferença de Ackermann ideal d* = δ_int − δ_ext [rad] para um ângulo médio `mean` ≥ 0.
///
/// Resolve cot(m − d/2) − cot(m + d/2) = t/L por bisecção (monótona em d).
pub fn ideal_ackermann_split(mean: f64, track: f64, wheelbase: f64) -> f64 {
    if mean <= 1e-12 {
        return 0.0;
    }
    let c = track / wheelbase;
    let g = |d: f64| 1.0 / (mean - d / 2.0).tan() - 1.0 / (mean + d / 2.0).tan() - c;
    // Limite superior: roda externa em ~0 e roda interna abaixo de 90°.
    let hi_max = (2.0 * mean).min(2.0 * (std::f64::consts::FRAC_PI_2 - mean)) * (1.0 - 1e-9);
    let (mut lo, mut hi) = (0.0, hi_max);
    if g(hi) <= 0.0 {
        return hi; // geometria degenerada (ângulos enormes)
    }
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if g(mid) > 0.0 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    0.5 * (lo + hi)
}

/// Ângulos das rodas a partir do ângulo MÉDIO de roda (rad, com sinal).
pub fn wheel_angles_from_mean(p: &VehicleParams, mean: f64) -> SteerAngles {
    let a = mean.abs();
    let d_ideal = ideal_ackermann_split(a, p.tf(), p.l());
    let d = p.ackermann_pct / 100.0 * d_ideal;
    let inner = a + d / 2.0;
    let outer = a - d / 2.0;
    if mean >= 0.0 {
        // curva à esquerda: roda esquerda é a interna
        SteerAngles { fl: inner, fr: outer }
    } else {
        SteerAngles { fl: -outer, fr: -inner }
    }
}

/// Ângulo médio de roda para um dado volante (já respeitando o batente).
pub fn mean_wheel_angle(p: &VehicleParams, delta_sw: f64) -> f64 {
    clamp_steering_wheel(p, delta_sw) / p.steering_ratio
}

/// δ_fl e δ_fr [rad] para um ângulo de volante δ_sw [rad].
pub fn wheel_angles(p: &VehicleParams, delta_sw: f64) -> SteerAngles {
    wheel_angles_from_mean(p, mean_wheel_angle(p, delta_sw))
}

/// (dδ_fl/dδ_sw, dδ_fr/dδ_sw) por diferença central.
pub fn wheel_angle_rates(p: &VehicleParams, delta_sw: f64) -> (f64, f64) {
    let m = mean_wheel_angle(p, delta_sw);
    let h = 1e-4;
    let up = wheel_angles_from_mean(p, m + h);
    let dn = wheel_angles_from_mean(p, m - h);
    let k = 1.0 / (2.0 * h * p.steering_ratio);
    ((up.fl - dn.fl) * k, (up.fr - dn.fr) * k)
}

/// Momento em torno do pino mestre de uma roda [N·m] (positivo = tende a esterçar para a esquerda).
/// `scrub_y` = +scrub (esquerda) ou −scrub (direita).
fn kingpin_moment(p: &VehicleParams, w: &FrontWheelLoad, scrub_y: f64) -> f64 {
    -(p.trail_mech() + w.pneumatic_trail) * w.fy - scrub_y * w.fx
}

/// Torque que o piloto precisa aplicar no volante para segurar o esterço [N·m].
/// Positivo = no mesmo sentido do ângulo que está curvando (o pneu "puxa" de volta).
pub fn driver_torque(
    p: &VehicleParams,
    delta_sw: f64,
    left: &FrontWheelLoad,
    right: &FrontWheelLoad,
) -> f64 {
    let (dl, dr) = wheel_angle_rates(p, delta_sw);
    let ml = kingpin_moment(p, left, p.scrub());
    let mr = kingpin_moment(p, right, -p.scrub());
    -(ml * dl + mr * dr)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p() -> VehicleParams {
        VehicleParams::default()
    }

    #[test]
    fn zero_volante_zero_roda() {
        let a = wheel_angles(&p(), 0.0);
        assert_eq!((a.fl, a.fr), (0.0, 0.0));
    }

    #[test]
    fn batente_135_graus_da_27_graus_medios() {
        let q = p();
        let sw = 135f64.to_radians();
        assert!((mean_wheel_angle(&q, sw).to_degrees() - 27.0).abs() < 1e-9);
        // Além do batente, nada muda.
        let a1 = wheel_angles(&q, sw);
        let a2 = wheel_angles(&q, 300f64.to_radians());
        assert_eq!(a1, a2);
        // O ângulo médio das duas rodas é preservado (a diferença é simétrica em torno dele).
        assert!((0.5 * (a1.fl + a1.fr) - mean_wheel_angle(&q, sw)).abs() < 1e-12);
    }

    #[test]
    fn ackermann_zero_e_paralelo() {
        let mut q = p();
        q.ackermann_pct = 0.0;
        let a = wheel_angles(&q, 100f64.to_radians());
        assert!((a.fl - a.fr).abs() < 1e-12);
    }

    #[test]
    fn ackermann_cem_satisfaz_a_identidade_geometrica() {
        let mut q = p();
        q.ackermann_pct = 100.0;
        for sw_deg in [10.0, 45.0, 90.0, 135.0] {
            let a = wheel_angles(&q, f64::to_radians(sw_deg));
            let lhs = 1.0 / a.fr.tan() - 1.0 / a.fl.tan(); // cot(ext) − cot(int)
            let rhs = q.tf() / q.l();
            assert!((lhs - rhs).abs() < 1e-9, "sw={sw_deg}: {lhs} vs {rhs}");
            assert!(a.fl > a.fr, "roda interna esterça mais");
        }
    }

    #[test]
    fn ackermann_parcial_e_fracao_da_diferenca_ideal() {
        let mut q = p();
        let sw = f64::to_radians(120.0);
        q.ackermann_pct = 100.0;
        let ideal = wheel_angles(&q, sw);
        q.ackermann_pct = 80.0;
        let parc = wheel_angles(&q, sw);
        let d_ideal = ideal.fl - ideal.fr;
        let d_parc = parc.fl - parc.fr;
        assert!((d_parc - 0.8 * d_ideal).abs() < 1e-12);
    }

    #[test]
    fn anti_ackermann_inverte_a_diferenca() {
        let mut q = p();
        q.ackermann_pct = -50.0;
        let a = wheel_angles(&q, 90f64.to_radians());
        assert!(a.fl < a.fr, "anti-Ackermann: roda interna esterça MENOS");
    }

    #[test]
    fn simetria_esquerda_direita() {
        let q = p();
        for sw_deg in [5.0, 60.0, 135.0] {
            let pos = wheel_angles(&q, f64::to_radians(sw_deg));
            let neg = wheel_angles(&q, f64::to_radians(-sw_deg));
            assert!((pos.fl + neg.fr).abs() < 1e-12);
            assert!((pos.fr + neg.fl).abs() < 1e-12);
        }
    }

    #[test]
    fn taxa_das_rodas_em_zero_vale_um_sobre_sr() {
        let q = p();
        let (dl, dr) = wheel_angle_rates(&q, 0.0);
        assert!((dl - 1.0 / q.steering_ratio).abs() < 1e-6);
        assert!((dr - 1.0 / q.steering_ratio).abs() < 1e-6);
    }

    #[test]
    fn torque_no_volante_reproduz_conta_manual() {
        // Paralelo (Ackermann 0) ⇒ dδ/dδsw = 1/SR em ambas as rodas, e sem Fx, sem scrub efetivo.
        let mut q = p();
        q.ackermann_pct = 0.0;
        let w = FrontWheelLoad { fx: 0.0, fy: 1000.0, pneumatic_trail: 0.020 };
        let t = driver_torque(&q, 30f64.to_radians(), &w, &w);
        let esperado = 2.0 * (q.trail_mech() + 0.020) * 1000.0 / q.steering_ratio;
        assert!((t - esperado).abs() < 1e-6, "{t} vs {esperado}");
        assert!(t > 0.0, "esterço à esquerda com Fy>0 ⇒ o piloto segura no mesmo sentido");
    }

    #[test]
    fn torque_cai_quando_o_trail_pneumatico_some() {
        let q = p();
        let sw = 60f64.to_radians();
        let cheio = FrontWheelLoad { fx: 0.0, fy: 1000.0, pneumatic_trail: 0.030 };
        let zero = FrontWheelLoad { pneumatic_trail: 0.0, ..cheio };
        assert!(driver_torque(&q, sw, &zero, &zero) < driver_torque(&q, sw, &cheio, &cheio));
    }

    #[test]
    fn scrub_com_frenagem_gera_toe_out() {
        // Frenagem (Fx<0) com scrub positivo: cada roda ganha momento de toe-out.
        // Roda esquerda: toe-out = esterçar à esquerda (+); direita: à direita (−).
        let q = p();
        let w = FrontWheelLoad { fx: -500.0, fy: 0.0, pneumatic_trail: 0.0 };
        assert!(kingpin_moment(&q, &w, q.scrub()) > 0.0);
        assert!(kingpin_moment(&q, &w, -q.scrub()) < 0.0);
    }
}
