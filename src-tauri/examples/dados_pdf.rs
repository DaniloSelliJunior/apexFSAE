//! Gera `docs/pdf/dados.json`, com os dados dos gráficos do PDF técnico (curvas do pneu, Ackermann,
//! análise do setup padrão, variação de TLLTD e efeito da asa):
//!   cd src-tauri && cargo run --release --no-default-features --example dados_pdf
use apex_fsae_lib::analysis::{analyze, steer_ramp_at, AnalysisConfig};
use apex_fsae_lib::vehicle::params::{ManeuverParams, VehicleParams};
use apex_fsae_lib::vehicle::{steering, tires};
use serde_json::json;

fn main() {
    let p = VehicleParams::default();
    let m = ManeuverParams::default();
    let cfg = AnalysisConfig::default();
    let fzs = [300.0, 500.0, 700.0, 1000.0, 1300.0];
    let curves: Vec<_> = fzs.iter().map(|&fz| json!({"fz": fz, "pts": tires::fy_curve(&p.tire, fz, 20.0, 161)})).collect();
    let load: Vec<_> = (1..=30)
        .map(|i| {
            let fz = i as f64 * 50.0;
            json!([fz, tires::cornering_stiffness(&p.tire, fz), tires::mu(&p.tire, fz) * fz, tires::peak_slip_angle(&p.tire, fz).to_degrees()])
        })
        .collect();
    let mut ack = vec![];
    for pct in [0.0, 50.0, 80.0, 100.0] {
        let mut q = p.clone();
        q.ackermann_pct = pct;
        let pts: Vec<_> = (0..=27)
            .map(|i| {
                let sw = i as f64 * 5.0;
                let a = steering::wheel_angles(&q, sw.to_radians());
                [sw, a.fl.to_degrees(), a.fr.to_degrees()]
            })
            .collect();
        ack.push(json!({"pct": pct, "pts": pts}));
    }
    let base = analyze(&p, &m, &cfg).unwrap();
    let mut b = p.clone();
    b.tlltd_front = 0.60;
    let var = analyze(&b, &m, &cfg).unwrap();
    let mut aero = vec![];
    for on in [false, true] {
        let mut q = p.clone();
        q.aero_enabled = on;
        let pts: Vec<_> = [30.0, 50.0, 70.0, 90.0, 110.0]
            .iter()
            .map(|&v| {
                let r = steer_ramp_at(&q, &m, &cfg, v);
                [v, r.ay_max_g, r.understeer_gradient_deg_g]
            })
            .collect();
        aero.push(json!({"on": on, "pts": pts}));
    }
    let out = json!({"params": p, "tire_curves": curves, "load": load, "ackermann": ack, "base": base, "var_tlltd60": var, "aero": aero});
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../docs/pdf/dados.json");
    std::fs::write(&path, serde_json::to_string(&out).unwrap()).unwrap();
    println!("gravado {}", path.display());
}
