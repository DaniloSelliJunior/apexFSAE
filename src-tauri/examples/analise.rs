//! Roda a bateria de análise da Etapa 5 no setup padrão, sem interface:
//!   cargo run --release --no-default-features --example analise
fn main() {
    let t = std::time::Instant::now();
    let r = apex_fsae_lib::analysis::analyze(&Default::default(), &Default::default(), &Default::default()).unwrap();
    println!("tempo {:.2}s  K={:.3}°/g  ay_max={:.3}  skid={:.2}s", t.elapsed().as_secs_f64(), r.ramp.understeer_gradient_deg_g, r.ramp.ay_max_g, r.ramp.skidpad_time_est_s);
    println!("rampa alta {} km/h: K={:.3}°/g ay_max={:.3}", r.ramp_high.speed_kmh, r.ramp_high.understeer_gradient_deg_g, r.ramp_high.ay_max_g);
    println!("varredura {} km/h: torque no batente {:.2} N·m (vertical {:.2}), meio curso ida {:.2} volta {:.2}", r.sweep.speed_kmh, r.sweep.torque_at_lock_nm, r.sweep.vertical_at_lock_nm, r.sweep.torque_half_out_nm, r.sweep.torque_half_back_nm);
    for s in r.steps { println!("{} km/h sw={:.1} ay={:.3} t_resp={:.3} t_pico={:.3} OS={:.1}% ganho={:.3}", s.speed_kmh, s.steering_wheel_deg, s.ay_ss_g, s.response_time_s, s.peak_time_s, s.overshoot_pct, s.yaw_gain); }
}
