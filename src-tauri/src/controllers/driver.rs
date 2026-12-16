//! Piloto virtual: Pure Pursuit sobre um caminho de referência.
//!
//! O ponto de referência é o eixo TRASEIRO (a geometria clássica do Pure Pursuit assume que ele
//! segue o arco que passa pelo ponto de lookahead). Com α o ângulo entre o eixo longitudinal e a
//! linha até o ponto de lookahead, e L_d a distância até ele:
//!
//! ```text
//! δ = atan( 2·L·sin(α) / L_d )          (ângulo MÉDIO de roda, cinemático)
//! δ_volante = δ · steering_ratio
//! ```
//!
//! O controlador é cinemático: ele não sabe do subesterço do pneu. Quem fecha o erro é a malha
//! (o carro sai para fora → o ponto de lookahead fica mais "por dentro" → mais esterço). Por isso
//! sobra um erro lateral em regime permanente perto do limite de aderência; ele é reportado
//! (`cross_track`) justamente para o engenheiro enxergar o quanto o setup subesterça.
//!
//! Para comparar dois setups "exatamente na mesma linha" (objetivo do projeto) basta rodar o
//! mesmo caminho e velocidade nos dois e comparar o erro lateral e o esforço no volante.

use crate::vehicle::dynamics::DynState;
use crate::vehicle::params::VehicleParams;

/// Raio da trajetória do Skidpad [m] (círculo de 18,25 m de diâmetro).
pub const SKIDPAD_R: f64 = 9.125;
/// Deslocamento lateral do slalom em relação à linha dos cones [m].
pub const SLALOM_AMP: f64 = 1.5;
/// Número de cones do slalom.
pub const SLALOM_CONES: usize = 8;

const PATH_STEP: f64 = 0.25;
/// Pontos à frente do último índice que entram na busca do ponto mais próximo (25 m).
const SEARCH_AHEAD: usize = 100;

/// Caminho como polilinha densa, com comprimento de arco acumulado.
#[derive(Debug, Clone)]
pub struct Path {
    pts: Vec<[f64; 2]>,
    cum: Vec<f64>,
    /// Índice até onde vai a prévia desenhada na UI (uma volta, no caso do círculo).
    preview_end: usize,
}

impl Path {
    fn from_pts(pts: Vec<[f64; 2]>, preview_end: usize) -> Self {
        let mut cum = Vec::with_capacity(pts.len());
        let mut acc = 0.0;
        for (i, p) in pts.iter().enumerate() {
            if i > 0 {
                acc += (p[0] - pts[i - 1][0]).hypot(p[1] - pts[i - 1][1]);
            }
            cum.push(acc);
        }
        let preview_end = preview_end.min(pts.len() - 1);
        Self { pts, cum, preview_end }
    }

    /// Círculo percorrido `laps` vezes a partir de `start_angle` [rad].
    pub fn circle(cx: f64, cy: f64, r: f64, ccw: bool, start_angle: f64, laps: usize) -> Self {
        let per_lap = ((2.0 * std::f64::consts::PI * r) / PATH_STEP).round() as usize;
        let dir = if ccw { 1.0 } else { -1.0 };
        let pts = (0..=per_lap * laps)
            .map(|k| {
                let th = start_angle + dir * 2.0 * std::f64::consts::PI * k as f64 / per_lap as f64;
                [cx + r * th.cos(), cy + r * th.sin()]
            })
            .collect();
        Self::from_pts(pts, per_lap)
    }

    /// Skidpad pela circunferência esquerda: o carro nasce na origem (ponto mais baixo do círculo
    /// de centro (0, R)) apontando para +x, então a volta é anti-horária.
    pub fn skidpad() -> Self {
        Self::circle(0.0, SKIDPAD_R, SKIDPAD_R, true, -std::f64::consts::FRAC_PI_2, 40)
    }

    /// Slalom: y(x) = A·cos(πx/s), com rampa de entrada e de saída. Passa à DIREITA do 1º cone
    /// (y = −A em x = s), à esquerda do 2º, e assim por diante.
    pub fn slalom(spacing: f64, n_cones: usize, amp: f64) -> Self {
        let x_end = spacing * (n_cones as f64 + 1.0) + 10.0;
        let n = (x_end / PATH_STEP).round() as usize;
        let pts: Vec<[f64; 2]> = (0..=n)
            .map(|k| {
                let x = k as f64 * PATH_STEP;
                let ramp_in = (x / spacing).min(1.0);
                let ramp_out = ((spacing * (n_cones as f64 + 1.0) - x) / spacing).clamp(0.0, 1.0);
                [x, amp * (std::f64::consts::PI * x / spacing).cos() * ramp_in * ramp_out]
            })
            .collect();
        let len = pts.len();
        Self::from_pts(pts, len)
    }

    pub fn points(&self) -> &[[f64; 2]] {
        &self.pts
    }

    /// Prévia para a UI, com no máximo `max_pts` pontos.
    pub fn preview(&self, max_pts: usize) -> Vec<[f64; 2]> {
        let slice = &self.pts[..=self.preview_end];
        let stride = slice.len().div_ceil(max_pts.max(2)).max(1);
        let mut out: Vec<[f64; 2]> = slice.iter().step_by(stride).copied().collect();
        if let Some(last) = slice.last() {
            out.push(*last);
        }
        out
    }
}

/// Saída do piloto a cada passo.
#[derive(Debug, Clone, Copy)]
pub struct DriverOut {
    /// Volante comandado [rad] (+ = esquerda).
    pub steer_sw: f64,
    /// Erro lateral do CG ao caminho [m] (+ = carro à ESQUERDA do caminho).
    pub cross_track: f64,
    /// Ponto de lookahead [m].
    pub lookahead: [f64; 2],
}

pub struct Driver {
    path: Path,
    idx: usize,
    /// `false` até o 1º passo: a primeira busca é GLOBAL (o piloto pode ser ligado com o carro em
    /// qualquer lugar); depois, só numa janela curta ao redor do último índice.
    acquired: bool,
}

fn wrap_pi(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI) - std::f64::consts::PI
}

impl Driver {
    pub fn new(path: Path) -> Self {
        Self { path, idx: 0, acquired: false }
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn reset(&mut self) {
        self.idx = 0;
        self.acquired = false;
    }

    /// Distância de lookahead [m]: cresce com a velocidade para estabilizar a malha.
    pub fn lookahead_distance(vx: f64) -> f64 {
        (1.5 + 0.25 * vx.max(0.0)).clamp(2.5, 12.0)
    }

    pub fn steer(&mut self, p: &VehicleParams, s: &DynState) -> DriverOut {
        let pts = &self.path.pts;
        let n = pts.len();

        // Ponto mais próximo, buscando numa janela CURTA ao redor do último. Ela precisa ser menor
        // que uma volta do círculo (229 pontos no Skidpad); com janela maior, o ponto da volta
        // seguinte empata em distância e o índice "pula" de volta em volta até esgotar o caminho.
        let (lo, hi) = if self.acquired {
            (self.idx.saturating_sub(20), (self.idx + SEARCH_AHEAD).min(n - 1))
        } else {
            (0, n - 1)
        };
        self.acquired = true;
        let (mut best, mut best_d) = (lo, f64::MAX);
        for (i, q) in pts.iter().enumerate().take(hi + 1).skip(lo) {
            let d = (q[0] - s.x).powi(2) + (q[1] - s.y).powi(2);
            if d < best_d {
                best_d = d;
                best = i;
            }
        }
        self.idx = best;

        // Projeta o carro no segmento mais próximo (entre o vértice mais próximo e um vizinho).
        // Tudo abaixo usa a posição PROJETADA (contínua), não o vértice: usar o vértice faz
        // o erro lateral e o alvo de lookahead saltarem em degraus de 0,25 m.
        let mut seg = (best.saturating_sub(1).min(n - 2), 0.0, f64::MAX);
        for i0 in [best.saturating_sub(1), best] {
            if i0 + 1 >= n {
                continue;
            }
            let (dx, dy) = (pts[i0 + 1][0] - pts[i0][0], pts[i0 + 1][1] - pts[i0][1]);
            let len2 = (dx * dx + dy * dy).max(1e-12);
            let t = (((s.x - pts[i0][0]) * dx + (s.y - pts[i0][1]) * dy) / len2).clamp(0.0, 1.0);
            let (fx, fy) = (pts[i0][0] + t * dx, pts[i0][1] + t * dy);
            let d2 = (s.x - fx).powi(2) + (s.y - fy).powi(2);
            if d2 < seg.2 {
                seg = (i0, t, d2);
            }
        }
        let (i0, t, _) = seg;
        let (tx, ty) = (pts[i0 + 1][0] - pts[i0][0], pts[i0 + 1][1] - pts[i0][1]);
        let tn = tx.hypot(ty).max(1e-9);
        // Erro lateral com sinal: distância à reta do segmento (produto vetorial tangente × deslocamento).
        let cross_track = (tx * (s.y - pts[i0][1]) - ty * (s.x - pts[i0][0])) / tn;
        // Posição do carro ao longo do caminho [m] (contínua).
        let s_arc = self.path.cum[i0] + t * tn;

        // Ponto de lookahead a Ld metros À FRENTE desse ponto, interpolado entre vértices.
        let target = s_arc + Self::lookahead_distance(s.vx);
        let mut k = i0 + 1;
        while k < n - 1 && self.path.cum[k] < target {
            k += 1;
        }
        let la = if self.path.cum[k] > target {
            let seg_len = (self.path.cum[k] - self.path.cum[k - 1]).max(1e-9);
            let f = ((target - self.path.cum[k - 1]) / seg_len).clamp(0.0, 1.0);
            [
                pts[k - 1][0] + f * (pts[k][0] - pts[k - 1][0]),
                pts[k - 1][1] + f * (pts[k][1] - pts[k - 1][1]),
            ]
        } else {
            pts[k]
        };

        // Pure Pursuit a partir do eixo traseiro.
        let (sp, cp) = s.psi.sin_cos();
        let (xr, yr) = (s.x - p.b() * cp, s.y - p.b() * sp);
        let (dx, dy) = (la[0] - xr, la[1] - yr);
        let ld = dx.hypot(dy).max(0.5);
        let alpha = wrap_pi(dy.atan2(dx) - s.psi);
        let delta = (2.0 * p.l() * alpha.sin()).atan2(ld);

        DriverOut { steer_sw: delta * p.steering_ratio, cross_track, lookahead: la }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn skidpad_comeca_na_origem_e_fica_no_raio_certo() {
        let p = Path::skidpad();
        let first = p.points()[0];
        assert!(first[0].abs() < 1e-9 && first[1].abs() < 1e-9, "começa em {first:?}");
        for q in p.points().iter().step_by(37) {
            let r = q[0].hypot(q[1] - SKIDPAD_R);
            assert!((r - SKIDPAD_R).abs() < 1e-9);
        }
        // anti-horário: o 2º ponto avança em +x
        assert!(p.points()[1][0] > 0.0);
    }

    #[test]
    fn slalom_alterna_de_lado_nos_cones() {
        let s = 9.0;
        let p = Path::slalom(s, SLALOM_CONES, SLALOM_AMP);
        let y_em = |x: f64| {
            let k = (x / PATH_STEP).round() as usize;
            p.points()[k][1]
        };
        assert!((y_em(s) + SLALOM_AMP).abs() < 1e-9, "1º cone: direita");
        assert!((y_em(2.0 * s) - SLALOM_AMP).abs() < 1e-9, "2º cone: esquerda");
        assert!((y_em(3.0 * s) + SLALOM_AMP).abs() < 1e-9);
        assert!(y_em(0.0).abs() < 1e-9, "rampa de entrada parte de y = 0");
    }

    #[test]
    fn preview_limita_a_quantidade_de_pontos() {
        let p = Path::skidpad();
        assert!(p.preview(300).len() <= 301);
        let q = Path::slalom(9.0, SLALOM_CONES, SLALOM_AMP);
        assert!(q.preview(300).len() <= 301);
    }

    #[test]
    fn lookahead_cresce_com_a_velocidade_e_satura() {
        assert_eq!(Driver::lookahead_distance(0.0), 2.5);
        assert!(Driver::lookahead_distance(10.0) > Driver::lookahead_distance(5.0));
        assert_eq!(Driver::lookahead_distance(100.0), 12.0);
    }

    #[test]
    fn em_cima_do_caminho_e_alinhado_esterco_quase_nulo_na_reta() {
        let mut d = Driver::new(Path::slalom(9.0, SLALOM_CONES, SLALOM_AMP));
        // Depois da rampa de saída o caminho é uma reta em y = 0.
        let s = DynState { x: 100.0, y: 0.0, psi: 0.0, vx: 8.0, vy: 0.0, r: 0.0, ax: 0.0, ay: 0.0 };
        let o = d.steer(&VehicleParams::default(), &s);
        assert!(o.steer_sw.abs() < 1e-6 && o.cross_track.abs() < 1e-6);
    }

    #[test]
    fn erro_lateral_tem_sinal_e_esterco_corrige_no_sentido_certo() {
        let q = VehicleParams::default();
        let mut d = Driver::new(Path::slalom(9.0, SLALOM_CONES, SLALOM_AMP));
        // Carro 1 m à ESQUERDA do caminho (y = +1), reta final: deve esterçar à DIREITA.
        let s = DynState { x: 100.0, y: 1.0, psi: 0.0, vx: 8.0, vy: 0.0, r: 0.0, ax: 0.0, ay: 0.0 };
        let o = d.steer(&q, &s);
        assert!((o.cross_track - 1.0).abs() < 1e-6, "cross = {}", o.cross_track);
        assert!(o.steer_sw < 0.0, "esquerda do caminho ⇒ esterça à direita");
    }
}
