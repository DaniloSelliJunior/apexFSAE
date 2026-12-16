//! Gravador de telemetria em memória + exportação CSV.
//!
//! Grava a 100 Hz de tempo de SIMULAÇÃO (independe de a UI estar a 60 Hz) e para ao atingir
//! `MAX_SAMPLES` (10 min), em vez de crescer sem limite.

use crate::sim::VehicleState;

/// 10 minutos a 100 Hz.
pub const MAX_SAMPLES: usize = 60_000;

const WHEELS: [&str; 4] = ["fl", "fr", "rl", "rr"];
const WHEEL_FIELDS: [&str; 7] = ["fz_n", "fx_n", "fy_n", "alpha_deg", "delta_deg", "saturation", "utilization"];

#[derive(Default)]
pub struct Recorder {
    rows: Vec<VehicleState>,
}

impl Recorder {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn clear(&mut self) {
        self.rows.clear();
    }

    pub fn len(&self) -> usize {
        self.rows.len()
    }

    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }

    pub fn is_full(&self) -> bool {
        self.rows.len() >= MAX_SAMPLES
    }

    /// Ignora amostras novas quando cheio.
    pub fn push(&mut self, s: VehicleState) {
        if !self.is_full() {
            self.rows.push(s);
        }
    }

    pub fn header() -> String {
        let mut cols: Vec<String> = [
            "t_s", "x_m", "y_m", "yaw_deg", "vx_ms", "vy_ms", "speed_kmh", "yaw_rate_deg_s", "ax_g", "ay_g",
            "body_slip_deg", "steering_wheel_deg", "steering_torque_nm", "target_speed_kmh", "cross_track_m",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        for w in WHEELS {
            for f in WHEEL_FIELDS {
                cols.push(format!("{w}_{f}"));
            }
        }
        cols.join(",")
    }

    /// CSV com separador `,` e ponto decimal. No Excel em pt-BR, importe via "Dados > De Texto/CSV"
    /// escolhendo vírgula como delimitador.
    pub fn to_csv(&self) -> String {
        let mut out = String::with_capacity(self.rows.len() * 400);
        out.push_str(&Self::header());
        out.push('\n');
        for s in &self.rows {
            let mut v: Vec<f64> = vec![
                s.t, s.x, s.y, s.yaw_deg, s.vx, s.vy, s.speed_kmh, s.yaw_rate_deg_s, s.ax_g, s.ay_g,
                s.body_slip_deg, s.steering_wheel_deg, s.steering_torque_nm, s.target_speed_kmh, s.cross_track_m,
            ];
            for w in &s.wheels {
                v.extend([w.fz_n, w.fx_n, w.fy_n, w.alpha_deg, w.delta_deg, w.saturation, w.utilization]);
            }
            let line: Vec<String> = v.iter().map(|x| format!("{x:.6}")).collect();
            out.push_str(&line.join(","));
            out.push('\n');
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::Simulator;
    use crate::vehicle::params::VehicleParams;

    fn amostra() -> VehicleState {
        Simulator::new(VehicleParams::default(), 10.0).snapshot()
    }

    #[test]
    fn csv_tem_uma_coluna_por_valor_em_todas_as_linhas() {
        let mut r = Recorder::new();
        r.push(amostra());
        r.push(amostra());
        let csv = r.to_csv();
        let linhas: Vec<&str> = csv.lines().collect();
        assert_eq!(linhas.len(), 3);
        let n = linhas[0].split(',').count();
        assert_eq!(n, 15 + 4 * 7);
        assert!(linhas.iter().all(|l| l.split(',').count() == n));
        assert!(linhas[0].contains("fr_alpha_deg") && linhas[0].starts_with("t_s,"));
    }

    #[test]
    fn para_de_gravar_quando_cheio() {
        let mut r = Recorder::new();
        let s = amostra();
        for _ in 0..MAX_SAMPLES + 10 {
            r.push(s.clone());
        }
        assert_eq!(r.len(), MAX_SAMPLES);
        assert!(r.is_full());
        r.clear();
        assert!(r.is_empty());
    }
}
