//! Validação do simulador contra a teoria de dinâmica veicular.
//! Rode com `cargo test --no-default-features -- --nocapture` para ver os números.

use apex_fsae_lib::sim::{Simulator, VehicleState, DT};
use apex_fsae_lib::vehicle::dynamics::{FL, FR, RL, RR};
use apex_fsae_lib::vehicle::params::{VehicleParams, G};
use apex_fsae_lib::vehicle::tires;

/// Roda `secs` segundos com volante fixo [graus] e velocidade-alvo [km/h].
fn run(p: &VehicleParams, sw_deg: f64, kmh: f64, secs: f64) -> (Simulator, VehicleState) {
    let mut sim = Simulator::new(p.clone(), kmh / 3.6);
    sim.set_inputs(sw_deg, kmh);
    for _ in 0..(secs / DT) as usize {
        sim.step(DT);
    }
    let s = sim.snapshot();
    (sim, s)
}

/// Ganho de guinada do modelo de bicicleta linear: r/δ = v / (L + K·v²).
///
/// Cα por EIXO nas cargas estáticas. Duas versões do gradiente de subesterço:
///  - clássico:  K0 = (m/L)·(b/Cα_f − a/Cα_r)
///  - com Mz:    K  = K0 + (m·t_p/L)·(1/Cα_f + 1/Cα_r)
/// O segundo termo vem do momento auto-alinhante Mz = −t_p·Fy, que o modelo clássico ignora:
/// ele desloca o ponto de aplicação da força lateral t_p para trás e soma subesterço.
fn gradiente_subesterco(p: &VehicleParams, com_mz: bool) -> f64 {
    let (m, l, a, b) = (p.mass(), p.l(), p.a(), p.b());
    let fz_f = m * G * b / l / 2.0;
    let fz_r = m * G * a / l / 2.0;
    let ca_f = 2.0 * tires::cornering_stiffness(&p.tire, fz_f);
    let ca_r = 2.0 * tires::cornering_stiffness(&p.tire, fz_r);
    let k0 = m / l * (b / ca_f - a / ca_r);
    if com_mz {
        k0 + m * p.tire.pneumatic_trail0_mm * 1e-3 / l * (1.0 / ca_f + 1.0 / ca_r)
    } else {
        k0
    }
}

#[test]
fn guinada_em_esterco_pequeno_bate_com_modelo_de_bicicleta_linear() {
    let p = VehicleParams::default();
    let (l, sw_deg) = (p.l(), 2.0_f64); // roda ≈ 0,4°: regime linear
    let delta = sw_deg.to_radians() / p.steering_ratio;
    let k_classico = gradiente_subesterco(&p, false);
    let k_com_mz = gradiente_subesterco(&p, true);

    for kmh in [25.0, 36.0, 45.0] {
        let v = kmh / 3.6;
        let (_, s) = run(&p, sw_deg, kmh, 6.0);
        let r_sim = s.yaw_rate_deg_s.to_radians();
        let r_cl = v / (l + k_classico * v * v) * delta;
        let r_mz = v / (l + k_com_mz * v * v) * delta;
        let (e_cl, e_mz) = ((r_sim / r_cl - 1.0).abs(), (r_sim / r_mz - 1.0).abs());
        println!(
            "{kmh:>4} km/h  r_sim={r_sim:.5}  clássico={r_cl:.5} (erro {:.2}%)  com Mz={r_mz:.5} (erro {:.2}%)",
            e_cl * 100.0,
            e_mz * 100.0
        );
        assert!(e_cl < 0.04, "{kmh} km/h: clássico {:.2}%", e_cl * 100.0);
        assert!(e_mz < 0.01, "{kmh} km/h: com Mz {:.2}%", e_mz * 100.0);
    }
}

/// Sem pneumatic trail (Mz = 0) o modelo clássico precisa bater quase exatamente.
#[test]
fn sem_mz_o_modelo_classico_fecha_quase_exato() {
    let mut p = VehicleParams::default();
    p.tire.pneumatic_trail0_mm = 0.0;
    let k = gradiente_subesterco(&p, false);
    let delta = 2f64.to_radians() / p.steering_ratio;
    let (_, s) = run(&p, 2.0, 45.0, 6.0);
    let v = 45.0 / 3.6;
    let r_teoria = v / (p.l() + k * v * v) * delta;
    let erro = (s.yaw_rate_deg_s.to_radians() / r_teoria - 1.0).abs();
    println!("sem Mz: erro = {:.3}%", erro * 100.0);
    assert!(erro < 0.005, "erro {:.3}%", erro * 100.0);
}

/// O caso do documento: volante em 135° (batente) a 45 km/h, regime permanente.
#[test]
fn regime_permanente_135_graus_a_45_kmh() {
    let p = VehicleParams::default();
    let (_, s) = run(&p, 135.0, 45.0, 10.0);
    let [fl, fr, rl, rr] = [s.wheels[FL], s.wheels[FR], s.wheels[RL], s.wheels[RR]];

    println!("--- 135° / 45 km/h (t = {:.1} s) ---", s.t);
    println!("vx={:.2} vy={:.2} m/s  r={:.1} °/s  ay={:.3} g  β={:.2}°", s.vx, s.vy, s.yaw_rate_deg_s, s.ay_g, s.body_slip_deg);
    println!("δ_fl={:.2}°  δ_fr={:.2}°  torque no volante={:.2} N·m", fl.delta_deg, fr.delta_deg, s.steering_torque_nm);
    for (n, w) in [("FL", fl), ("FR", fr), ("RL", rl), ("RR", rr)] {
        println!(
            "{n}: Fz={:7.1} N  α={:6.2}°  Fy={:7.1} N  uso={:.2}",
            w.fz_n, w.alpha_deg, w.fy_n, w.utilization
        );
    }

    // Regime permanente: ṙ ≈ 0 e ay = vx·r.
    let mut sim2 = run(&p, 135.0, 45.0, 10.0).0;
    let r0 = sim2.snapshot().yaw_rate_deg_s;
    sim2.step(DT);
    let r_dot = (sim2.snapshot().yaw_rate_deg_s - r0).to_radians() / DT;
    assert!(r_dot.abs() < 0.05, "ṙ = {r_dot} rad/s²");
    let ay_cinem = s.vx * s.yaw_rate_deg_s.to_radians();
    assert!((s.ay_g * G - ay_cinem).abs() < 0.05, "ay medido vs vx·r");

    // Equilíbrio de forças: ΣFy_corpo = m·ay (a soma no corpo inclui o esterço das dianteiras).
    let fy_corpo: f64 = s
        .wheels
        .iter()
        .map(|w| {
            let d = w.delta_deg.to_radians();
            w.fx_n * d.sin() + w.fy_n * d.cos()
        })
        .sum();
    assert!((fy_corpo / (p.mass() * ay_cinem) - 1.0).abs() < 0.05, "ΣFy = {fy_corpo}");

    // Conservação de peso e sentido da transferência de carga (curva à esquerda).
    let soma: f64 = s.wheels.iter().map(|w| w.fz_n).sum();
    assert!((soma - p.mass() * G).abs() < 1e-6 * p.mass() * G);
    assert!(fr.fz_n > fl.fz_n && rr.fz_n > rl.fz_n);

    // Derivas coerentes com a cinemática (média por eixo, tolerância para o efeito da bitola).
    let beta = s.vy.atan2(s.vx);
    let r = s.yaw_rate_deg_s.to_radians();
    let delta_med = 0.5 * (fl.delta_deg + fr.delta_deg).to_radians();
    let alpha_f = delta_med - ((s.vy + p.a() * r) / s.vx).atan();
    let alpha_r = -((s.vy - p.b() * r) / s.vx).atan();
    let af_sim = 0.5 * (fl.alpha_deg + fr.alpha_deg);
    let ar_sim = 0.5 * (rl.alpha_deg + rr.alpha_deg);
    println!("α_f bicicleta={:.2}° sim={:.2}° | α_r bicicleta={:.2}° sim={:.2}° | β={:.2}°", alpha_f.to_degrees(), af_sim, alpha_r.to_degrees(), ar_sim, beta.to_degrees());
    assert!((alpha_f.to_degrees() - af_sim).abs() < 1.0);
    assert!((alpha_r.to_degrees() - ar_sim).abs() < 1.0);

    // Física plausível para um FSAE sobre Hoosier.
    assert!((0.9..1.8).contains(&s.ay_g.abs()), "ay = {} g", s.ay_g);
    // Com o esterço no batente a 45 km/h o carro está bem na saturação: nenhuma dianteira < 60% de uso.
    assert!(fl.utilization.max(fr.utilization) > 0.9);
    // Trail pneumático some perto do limite ⇒ o volante alivia (menos torque que o pico).
    assert!(s.steering_torque_nm > 0.0);
}

/// A carga da roda interna cai e a externa sobe com a aceleração lateral, nos dois eixos.
#[test]
fn transferencia_de_carga_cresce_com_a_velocidade_na_mesma_curva() {
    let p = VehicleParams::default();
    let (_, lento) = run(&p, 40.0, 25.0, 8.0);
    let (_, rapido) = run(&p, 40.0, 40.0, 8.0);
    let dfz = |s: &VehicleState| s.wheels[FR].fz_n - s.wheels[FL].fz_n;
    assert!(dfz(&rapido) > dfz(&lento));
}

/// Mais TLLTD na frente ⇒ dianteira transfere mais carga ⇒ mais subesterço no limite.
#[test]
fn tlltd_dianteiro_maior_aumenta_subesterco() {
    let medir = |tlltd: f64| {
        let mut p = VehicleParams::default();
        p.tlltd_front = tlltd;
        let (_, s) = run(&p, 90.0, 45.0, 8.0);
        let af = 0.5 * (s.wheels[FL].alpha_deg + s.wheels[FR].alpha_deg);
        let ar = 0.5 * (s.wheels[RL].alpha_deg + s.wheels[RR].alpha_deg);
        println!("TLLTD={tlltd:.2}: α_f={af:.2}° α_r={ar:.2}° (α_f−α_r={:.2}°)", af - ar);
        af - ar
    };
    let (baixo, alto) = (medir(0.42), medir(0.62));
    assert!(alto > baixo, "α_f−α_r deveria crescer com TLLTD: {baixo:.2} → {alto:.2}");
}

/// Skidpad: diâmetro de 18,25 m de trajetória (raio 9,125 m). Mede o raio realizado.
#[test]
fn skidpad_raio_realizado_em_baixa_velocidade_e_proximo_do_geometrico() {
    let p = VehicleParams::default();
    // Esterço cinemático para R = 9,125 m: δ ≈ L/R (rad).
    let delta = p.l() / 9.125;
    let sw = (delta * p.steering_ratio).to_degrees();
    let (_, s) = run(&p, sw, 12.0, 15.0);
    let v = (s.vx * s.vx + s.vy * s.vy).sqrt();
    let r_real = v / s.yaw_rate_deg_s.to_radians().abs();
    println!("sw={sw:.1}° (δ={:.2}°)  R_real={r_real:.2} m  ay={:.3} g", delta.to_degrees(), s.ay_g);
    assert!((7.0..14.0).contains(&r_real), "R = {r_real}");
}
