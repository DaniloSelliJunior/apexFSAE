//! O piloto virtual precisa seguir o caminho de forma repetível: é o que permite comparar dois
//! setups "exatamente na mesma linha". Rode com `-- --nocapture` para ver os números.

use apex_fsae_lib::sim::{Simulator, DT};
use apex_fsae_lib::vehicle::params::{ManeuverParams, VehicleParams};

const SLALOM_CONES: usize = 8;

/// Provas padrão com o espaçamento do slalom dado.
fn mp(spacing: f64) -> ManeuverParams {
    ManeuverParams { slalom_spacing_m: spacing, ..Default::default() }
}

struct Run {
    max_abs_ct: f64,
    rms_ct: f64,
    mean_torque: f64,
    max_ay_g: f64,
    min_cone_dist: f64,
    samples: Vec<(f64, f64, f64)>, // x, y, cross_track
}

/// Roda o piloto por `secs` s e mede o erro lateral depois de `settle` s.
fn run(p: &VehicleParams, mode: &str, spacing: f64, kmh: f64, secs: f64, settle: f64, cones: &[(f64, f64)]) -> Run {
    let mut sim = Simulator::new(p.clone(), kmh / 3.6);
    sim.set_driver(mode, &mp(spacing)).unwrap();
    sim.set_inputs(0.0, kmh);
    let (mut max_ct, mut sum2, mut n, mut tq, mut max_ay) = (0.0_f64, 0.0, 0usize, 0.0, 0.0_f64);
    let mut min_cone = f64::MAX;
    let mut samples = Vec::new();
    for i in 0..(secs / DT) as usize {
        sim.step(DT);
        if i % 10 == 0 {
            let s = sim.snapshot();
            for c in cones {
                min_cone = min_cone.min((s.x - c.0).hypot(s.y - c.1));
            }
            if s.t > settle {
                max_ct = max_ct.max(s.cross_track_m.abs());
                sum2 += s.cross_track_m * s.cross_track_m;
                tq += s.steering_torque_nm;
                n += 1;
            }
            max_ay = max_ay.max(s.ay_g.abs());
            samples.push((s.x, s.y, s.cross_track_m));
        }
    }
    Run { max_abs_ct: max_ct, rms_ct: (sum2 / n as f64).sqrt(), mean_torque: tq / n as f64, max_ay_g: max_ay, min_cone_dist: min_cone, samples }
}

#[test]
fn skidpad_a_30_kmh_segue_o_circulo() {
    let p = VehicleParams::default();
    let r = run(&p, "skidpad", 9.0, 30.0, 30.0, 6.0, &[]);
    println!("skidpad 30 km/h: máx|ct|={:.3} m  rms={:.3} m  T̄={:.2} N·m  ay_max={:.2} g", r.max_abs_ct, r.rms_ct, r.mean_torque, r.max_ay_g);
    assert!(r.max_abs_ct < 0.3, "erro máx {:.2} m", r.max_abs_ct);
    // ay em regime permanente = v²/R (cinemática pura, independe do pneu).
    let ay_teoria = (30.0f64 / 3.6).powi(2) / 9.125 / 9.81;
    assert!((r.max_ay_g - ay_teoria).abs() / ay_teoria < 0.08, "ay {:.3} g vs v²/R {:.3} g", r.max_ay_g, ay_teoria);
}

#[test]
fn skidpad_a_40_kmh_perto_do_limite_ainda_fecha_a_volta() {
    let p = VehicleParams::default();
    let r = run(&p, "skidpad", 9.0, 40.0, 30.0, 6.0, &[]);
    println!("skidpad 40 km/h: máx|ct|={:.3} m  rms={:.3} m  T̄={:.2} N·m  ay_max={:.2} g", r.max_abs_ct, r.rms_ct, r.mean_torque, r.max_ay_g);
    assert!(r.max_abs_ct < 0.8, "erro máx {:.2} m", r.max_abs_ct);
}

#[test]
fn slalom_9m_a_25_kmh_nao_atinge_cones() {
    let p = VehicleParams::default();
    let cones: Vec<(f64, f64)> = (1..=SLALOM_CONES).map(|i| (9.0 * i as f64, 0.0)).collect();
    let r = run(&p, "slalom", 9.0, 25.0, 14.0, 0.0, &cones);
    println!("slalom 9 m / 25 km/h: máx|ct|={:.3} m  rms={:.3} m  dist. mín. ao cone={:.2} m  ay_max={:.2} g", r.max_abs_ct, r.rms_ct, r.min_cone_dist, r.max_ay_g);
    // O CG passa a ≥ 0,9 m de qualquer cone (a meia-largura do carro com pneus é ~0,7 m).
    assert!(r.min_cone_dist > 0.9, "CG chegou a {:.2} m de um cone", r.min_cone_dist);
    assert!(r.max_abs_ct < 1.0);
    // Passou de verdade pelo outro lado de cada cone (alterna direita/esquerda).
    for i in 1..=SLALOM_CONES {
        let x = 9.0 * i as f64;
        let y_perto = r.samples.iter().min_by(|a, b| (a.0 - x).abs().partial_cmp(&(b.0 - x).abs()).unwrap()).unwrap().1;
        let esperado_sinal = if i % 2 == 1 { -1.0 } else { 1.0 };
        assert!(y_perto * esperado_sinal > 0.3, "cone {i}: y = {y_perto:.2}");
    }
}

/// O objetivo do projeto: mesmo piloto, mesma linha, dois setups ⇒ diferenças atribuíveis ao setup.
#[test]
fn mesmo_caminho_dois_setups_mostram_diferenca_de_subesterco() {
    let base = VehicleParams::default();
    let mut dianteiro = base.clone();
    dianteiro.tlltd_front = 0.65; // mais transferência na frente ⇒ mais subesterço
    let a = run(&base, "skidpad", 9.0, 40.0, 30.0, 8.0, &[]);
    let b = run(&dianteiro, "skidpad", 9.0, 40.0, 30.0, 8.0, &[]);
    println!("TLLTD 0,52: rms={:.3} m  T̄={:.2} N·m | TLLTD 0,65: rms={:.3} m  T̄={:.2} N·m", a.rms_ct, a.mean_torque, b.rms_ct, b.mean_torque);
    // Mais TLLTD na frente ⇒ mais subesterço ⇒ o carro sai mais da linha com o MESMO piloto.
    assert!(b.rms_ct > a.rms_ct + 0.05, "esperava mais erro com TLLTD 0,65: {:.3} vs {:.3}", b.rms_ct, a.rms_ct);
}

#[test]
fn modo_invalido_e_manual_voltam_a_sem_piloto() {
    let mut sim = Simulator::new(VehicleParams::default(), 8.0);
    assert!(sim.set_driver("foo", &mp(9.0)).is_err());
    assert!(sim.set_driver("slalom", &mp(1.0)).is_err());
    assert!(!sim.set_driver("skidpad", &mp(9.0)).unwrap().is_empty());
    assert!(sim.snapshot().lookahead.is_none(), "antes do 1º passo ainda não há saída do piloto");
    sim.step(DT);
    assert!(sim.snapshot().driver_active && sim.snapshot().lookahead.is_some());
    assert!(sim.set_driver("manual", &mp(9.0)).unwrap().is_empty());
    sim.step(DT);
    let s = sim.snapshot();
    assert!(!s.driver_active && s.lookahead.is_none() && s.cross_track_m == 0.0);
}

/// O comando do piloto precisa ser CONTÍNUO. Se o lookahead saltar de vértice em vértice, o
/// torque no volante vira uma escada serrilhada. Mede o "ruído" como a 2ª diferença do torque.
#[test]
fn torque_no_volante_do_piloto_e_suave() {
    let mut sim = Simulator::new(VehicleParams::default(), 25.0 / 3.6);
    sim.set_driver("slalom", &mp(9.0)).unwrap();
    sim.set_inputs(0.0, 25.0);
    let mut tq = Vec::new();
    for i in 0..8000 {
        sim.step(DT);
        if i % 10 == 0 && i > 1000 {
            tq.push(sim.snapshot().steering_torque_nm);
        }
    }
    let d2: Vec<f64> = tq.windows(3).map(|w| w[2] - 2.0 * w[1] + w[0]).collect();
    let rms = (d2.iter().map(|x| x * x).sum::<f64>() / d2.len() as f64).sqrt();
    let amp = tq.iter().cloned().fold(f64::MIN, f64::max) - tq.iter().cloned().fold(f64::MAX, f64::min);
    println!("torque: amplitude={amp:.2} N·m  rms(Δ²)={rms:.4} N·m  (razão {:.4})", rms / amp);
    assert!(rms / amp < 0.01, "torque serrilhado: razão {:.4}", rms / amp);
}
