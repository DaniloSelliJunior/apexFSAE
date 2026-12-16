//! Modelo de pneu: Magic Formula lateral sensível à carga + atrito combinado (elipse).
//!
//! Convenção SAE-like adotada em todo o projeto:
//!   α > 0  ⇒  Fy > 0 (força para a esquerda do pneu),
//!   Mz = −t_p·Fy   (momento auto-alinhante sempre restaurador).
//! Com a roda se movendo para a DIREITA em relação ao próprio plano (vyw < 0), α = −atan(vyw/vxw) > 0.

use crate::vehicle::params::TireParams;

/// Regularização da velocidade longitudinal no cálculo de α [m/s].
/// Evita a singularidade de atan(vy/vx) quando vx → 0 (o modelo de deriva não vale em baixa
/// velocidade; abaixo de ~2 m/s trate o resultado como qualitativo).
pub const V_EPS: f64 = 0.5;

/// Resultado do cálculo de força de um pneu.
#[derive(Debug, Clone, Copy, Default)]
pub struct TireOut {
    /// Força lateral no referencial da roda [N].
    pub fy: f64,
    /// Momento auto-alinhante do pneu [N·m].
    pub mz: f64,
    /// Trail pneumático instantâneo [m].
    pub trail: f64,
    /// Atrito máximo disponível μ(Fz).
    pub mu: f64,
    /// Uso do atrito: √(Fx²+Fy²)/(μ·Fz). ≥ 1 significa saturação.
    pub utilization: f64,
}

/// Ângulo de deriva [rad] a partir da velocidade do ponto de contato no referencial da roda.
pub fn slip_angle(vxw: f64, vyw: f64) -> f64 {
    (-vyw).atan2((vxw * vxw + V_EPS * V_EPS).sqrt())
}

/// Coeficiente de atrito de pico com sensibilidade à carga: μ(Fz) = μ0 + dμ/dFz·(Fz − Fz0).
pub fn mu(t: &TireParams, fz: f64) -> f64 {
    (t.mu_peak + t.mu_load_slope * (fz - t.fz0_n)).max(0.3)
}

/// Rigidez de curvatura Cα(Fz) [N/rad]: cresce com Fz mas satura (sensibilidade à carga).
pub fn cornering_stiffness(t: &TireParams, fz: f64) -> f64 {
    if fz <= 0.0 {
        return 0.0;
    }
    t.cs_c1 * t.fz0_n * (2.0 * (fz / (t.cs_c2 * t.fz0_n)).atan()).sin()
}

/// Fy puro (sem força longitudinal) [N].
pub fn fy_pure(t: &TireParams, fz: f64, alpha: f64) -> f64 {
    if fz <= 1.0 {
        return 0.0; // roda no ar
    }
    let d = mu(t, fz) * fz;
    let b = cornering_stiffness(t, fz) / (t.shape_c * d);
    let ba = b * alpha;
    d * (t.shape_c * (ba - t.curvature_e * (ba - ba.atan())).atan()).sin()
}

/// Trail pneumático [m]: máximo em α = 0 e cai (cosseno) até zero em `trail_zero_alpha_deg`.
/// É por isso que o volante "alivia" quando o pneu chega perto do limite.
pub fn pneumatic_trail(t: &TireParams, alpha: f64) -> f64 {
    let x = (alpha.abs() / t.trail_zero_alpha_deg.to_radians()).min(1.0);
    t.pneumatic_trail0_mm * 1e-3 * (std::f64::consts::FRAC_PI_2 * x).cos()
}

/// Força do pneu com atrito combinado.
///
/// `fx` é a força longitudinal JÁ limitada a ±μ·Fz. A elipse de atrito reduz Fy:
/// Fy = Fy0·√(1 − (Fx/(μFz))²).
pub fn tire_forces(t: &TireParams, fz: f64, alpha: f64, fx: f64) -> TireOut {
    if fz <= 1.0 {
        return TireOut { mu: mu(t, 0.0), ..Default::default() };
    }
    let m = mu(t, fz);
    let fmax = m * fz;
    let ratio = (fx / fmax).clamp(-1.0, 1.0);
    let fy = fy_pure(t, fz, alpha) * (1.0 - ratio * ratio).sqrt();
    let trail = pneumatic_trail(t, alpha);
    TireOut {
        fy,
        mz: -trail * fy,
        trail,
        mu: m,
        utilization: (fx * fx + fy * fy).sqrt() / fmax,
    }
}

/// Ângulo de deriva do pico de Fy puro [rad], em forma fechada + bisecção.
///
/// O pico ocorre quando o argumento do atan externo vale tan(π/(2C)). Com u = B·α, o argumento
/// é g(u) = u − E·(u − atan u), monotônico para E ≤ 1, então basta inverter g.
pub fn peak_slip_angle(t: &TireParams, fz: f64) -> f64 {
    if fz <= 1.0 {
        return 0.0;
    }
    let d = mu(t, fz) * fz;
    let b = cornering_stiffness(t, fz) / (t.shape_c * d);
    let alvo = (std::f64::consts::FRAC_PI_2 / t.shape_c).tan();
    let g = |u: f64| u - t.curvature_e * (u - u.atan());
    let (mut lo, mut hi) = (0.0, 1.0);
    while g(hi) < alvo && hi < 1e6 {
        hi *= 2.0;
    }
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if g(mid) < alvo {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi) / b
}

/// Curva Fy×α pura para `fz`, de −`alpha_max_deg` a +`alpha_max_deg`, em `n` pontos
/// ([α em graus, Fy em N]). Alimenta o gráfico "onde cada roda está trabalhando".
pub fn fy_curve(t: &TireParams, fz: f64, alpha_max_deg: f64, n: usize) -> Vec<[f64; 2]> {
    let n = n.max(2);
    (0..n)
        .map(|i| {
            let a = -alpha_max_deg + 2.0 * alpha_max_deg * i as f64 / (n - 1) as f64;
            [a, fy_pure(t, fz, a.to_radians())]
        })
        .collect()
}

/// Saturação em deriva: |α|/α_pico. 1 = no pico, > 1 = além do pico (pneu escorregando).
/// É o melhor indicador para colorir o vetor de força, pois Fy CAI depois do pico e a
/// razão Fy/(μFz) sozinha subestima um pneu que já passou do limite.
pub fn slip_saturation(t: &TireParams, fz: f64, alpha: f64) -> f64 {
    let pk = peak_slip_angle(t, fz);
    if pk <= 0.0 {
        0.0
    } else {
        alpha.abs() / pk
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tire() -> TireParams {
        TireParams::default()
    }

    #[test]
    fn fy_zero_em_alpha_zero_e_impar() {
        let t = tire();
        assert_eq!(fy_pure(&t, 800.0, 0.0), 0.0);
        for a in [0.01, 0.05, 0.1, 0.2] {
            let p = fy_pure(&t, 800.0, a);
            let n = fy_pure(&t, 800.0, -a);
            assert!((p + n).abs() < 1e-9, "Fy deve ser ímpar em α");
            assert!(p > 0.0);
        }
    }

    #[test]
    fn slope_inicial_igual_a_rigidez_de_curvatura() {
        let t = tire();
        for fz in [300.0, 700.0, 1200.0] {
            let da = 1e-5;
            let slope = fy_pure(&t, fz, da) / da;
            let ca = cornering_stiffness(&t, fz);
            assert!((slope / ca - 1.0).abs() < 1e-3, "Fz={fz}: {slope} vs {ca}");
        }
    }

    #[test]
    fn pico_analitico_bate_com_varredura_numerica() {
        let t = tire();
        for fz in [250.0, 500.0, 700.0, 1000.0, 1500.0] {
            let analitico = peak_slip_angle(&t, fz);
            let (mut best_a, mut best_f, mut a) = (0.0, 0.0, 0.0);
            while a < 0.6 {
                let f = fy_pure(&t, fz, a);
                if f > best_f {
                    best_f = f;
                    best_a = a;
                }
                a += 1e-5;
            }
            assert!((analitico - best_a).abs() < 2e-4, "Fz={fz}: {analitico} vs {best_a}");
        }
    }

    #[test]
    fn curva_e_simetrica_e_tem_o_numero_pedido_de_pontos() {
        let c = fy_curve(&tire(), 800.0, 20.0, 41);
        assert_eq!(c.len(), 41);
        assert!((c[0][0] + 20.0).abs() < 1e-12 && (c[40][0] - 20.0).abs() < 1e-12);
        assert!((c[0][1] + c[40][1]).abs() < 1e-9, "Fy ímpar em α");
        assert!(c[20][1].abs() < 1e-9, "Fy(0) = 0");
    }

    #[test]
    fn saturacao_passa_de_um_alem_do_pico() {
        let t = tire();
        let pk = peak_slip_angle(&t, 700.0);
        assert!((slip_saturation(&t, 700.0, pk) - 1.0).abs() < 1e-12);
        assert!(slip_saturation(&t, 700.0, 2.0 * pk) > 1.0);
        assert!(slip_saturation(&t, 700.0, 0.0) == 0.0);
    }

    #[test]
    fn pico_em_deriva_e_atrito_realistas() {
        let t = tire();
        let a_pk = peak_slip_angle(&t, 700.0).to_degrees();
        assert!((4.0..=10.0).contains(&a_pk), "α de pico = {a_pk:.2}°");
        let mu_eff = (0..600)
            .map(|i| fy_pure(&t, 700.0, i as f64 * 1e-3))
            .fold(0.0, f64::max)
            / 700.0;
        assert!((1.4..=1.7).contains(&mu_eff), "μ efetivo de pico = {mu_eff:.3}");
    }

    #[test]
    fn sensibilidade_a_carga_fy_cresce_mas_menos_que_proporcional() {
        let t = tire();
        let pico = |fz: f64| (0..600).map(|i| fy_pure(&t, fz, i as f64 * 1e-3)).fold(0.0, f64::max);
        let (f1, f2) = (pico(500.0), pico(1000.0));
        assert!(f2 > f1, "mais carga => mais força");
        assert!(f2 < 2.0 * f1, "dobrar a carga não dobra a força (μ cai com Fz)");
        assert!(mu(&t, 1000.0) < mu(&t, 500.0));
    }

    #[test]
    fn trail_pneumatico_cai_ate_zero() {
        let t = tire();
        let t0 = pneumatic_trail(&t, 0.0);
        assert!((t0 - 0.030).abs() < 1e-12);
        assert!(pneumatic_trail(&t, 0.05) < t0);
        assert!(pneumatic_trail(&t, 11f64.to_radians()).abs() < 1e-12);
        assert!(pneumatic_trail(&t, 0.5).abs() < 1e-12);
    }

    #[test]
    fn mz_e_restaurador() {
        let o = tire_forces(&tire(), 800.0, 0.05, 0.0);
        assert!(o.fy > 0.0 && o.mz < 0.0);
    }

    #[test]
    fn elipse_de_atrito_reduz_fy_e_respeita_limite() {
        let t = tire();
        let puro = tire_forces(&t, 800.0, 0.1, 0.0);
        let fmax = puro.mu * 800.0;
        let comb = tire_forces(&t, 800.0, 0.1, 0.8 * fmax);
        assert!(comb.fy < puro.fy);
        assert!(comb.utilization <= 1.0 + 1e-9, "utilização {}", comb.utilization);
        // Fx no limite ⇒ nenhuma força lateral sobra.
        let lim = tire_forces(&t, 800.0, 0.1, fmax);
        assert!(lim.fy.abs() < 1e-9);
    }

    #[test]
    fn roda_no_ar_nao_gera_forca() {
        let o = tire_forces(&tire(), 0.0, 0.1, 0.0);
        assert_eq!(o.fy, 0.0);
        assert_eq!(o.mz, 0.0);
    }

    #[test]
    fn convencao_de_sinal_do_slip() {
        // Roda deslizando para a direita (vyw < 0) ⇒ α > 0 ⇒ força para a esquerda.
        assert!(slip_angle(10.0, -1.0) > 0.0);
        assert!(slip_angle(10.0, 1.0) < 0.0);
        // Sem velocidade lateral, α = 0; e é finito com vx = 0.
        assert_eq!(slip_angle(10.0, 0.0), 0.0);
        assert!(slip_angle(0.0, -1.0).is_finite());
    }
}
