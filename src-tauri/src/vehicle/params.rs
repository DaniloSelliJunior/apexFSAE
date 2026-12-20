//! Parâmetros de setup do protótipo FSAE.
//!
//! Os campos usam as unidades que o engenheiro enxerga no painel (mm, graus, kg) e levam o
//! sufixo da unidade no nome. Todo o cálculo usa os acessores SI abaixo (`l()`, `a()`, ...),
//! então nenhuma conversão de unidade fica espalhada pelo código de física.
//!
//! Convenção de eixos (ISO 8855 simplificada): x para frente, y para a ESQUERDA, z para cima,
//! guinada positiva = anti-horário (curva à esquerda), esterço positivo = esquerda.

use serde::{Deserialize, Serialize};

/// Aceleração da gravidade [m/s²].
pub const G: f64 = 9.81;

/// Parâmetros do pneu (Magic Formula lateral, MF 5.2 simplificada).
///
/// Fy = D·sin( C·atan( Bα − E·(Bα − atan(Bα)) ) ),   D = μ(Fz)·Fz,   B = Cα(Fz)/(C·D)
///
/// Os valores default são ORDENS DE GRANDEZA para um Hoosier 18x7.5-10 (R25B). Para correlação
/// real, ajuste com os dados do TTC (Tire Test Consortium): `mu_peak`, `mu_load_slope`,
/// `cs_c1`, `cs_c2`, `shape_c` e `curvature_e`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct TireParams {
    /// Carga vertical nominal [N] em que os coeficientes são referenciados.
    pub fz0_n: f64,
    /// Coeficiente de atrito de pico em `fz0_n`.
    pub mu_peak: f64,
    /// Sensibilidade do atrito à carga dμ/dFz [1/N] (negativo: μ cai quando Fz sobe).
    pub mu_load_slope: f64,
    /// Fator de forma C.
    pub shape_c: f64,
    /// Fator de curvatura E.
    pub curvature_e: f64,
    /// Rigidez de curvatura: Cα(Fz) = c1·Fz0·sin(2·atan(Fz/(c2·Fz0))) [N/rad].
    pub cs_c1: f64,
    /// Ver `cs_c1`.
    pub cs_c2: f64,
    /// Trail pneumático com α = 0 [mm].
    pub pneumatic_trail0_mm: f64,
    /// Ângulo de deriva em que o trail pneumático chega a zero [graus].
    pub trail_zero_alpha_deg: f64,
    /// Raio do pneu carregado [mm] (18" de diâmetro externo).
    pub radius_mm: f64,
}

impl Default for TireParams {
    fn default() -> Self {
        Self {
            fz0_n: 700.0,
            mu_peak: 1.55,
            mu_load_slope: -2.0e-4,
            shape_c: 1.4,
            curvature_e: -1.0,
            cs_c1: 30.0,
            cs_c2: 1.8,
            pneumatic_trail0_mm: 30.0,
            trail_zero_alpha_deg: 11.0,
            radius_mm: 228.6,
        }
    }
}

/// Setup completo do veículo.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct VehicleParams {
    // ---- Massa e geometria ----
    /// Massa total com piloto [kg].
    pub mass_kg: f64,
    /// Fração do peso sobre o eixo dianteiro (0..1).
    pub front_weight_dist: f64,
    /// Entre-eixos [mm].
    pub wheelbase_mm: f64,
    /// Bitola dianteira [mm].
    pub track_front_mm: f64,
    /// Bitola traseira [mm].
    pub track_rear_mm: f64,
    /// Altura do CG [mm].
    pub cg_height_mm: f64,
    /// Momento de inércia em guinada Iz [kg·m²].
    pub yaw_inertia_kgm2: f64,

    // ---- Direção ----
    /// Curso máximo do volante para cada lado (batente) [graus].
    pub steering_lock_deg: f64,
    /// Steering ratio: graus de volante por grau de roda (ângulo médio).
    pub steering_ratio: f64,
    /// Ackermann [%]: 100 = ideal, 0 = paralelo, negativo = anti-Ackermann.
    pub ackermann_pct: f64,
    /// Ângulo de caster [graus]. Junto com `caster_offset_mm` define o trail mecânico.
    pub caster_deg: f64,
    /// Offset do cubo (caster offset) [mm]: distância, perpendicular ao eixo do pino mestre, do
    /// centro da roda à frente desse eixo. Positivo REDUZ o trail. Trail mecânico no solo:
    ///   t_mec = R·tan(caster) − offset/cos(caster)
    pub caster_offset_mm: f64,
    /// Scrub radius [mm] (positivo: contato do pneu fora do eixo do pino mestre).
    pub scrub_radius_mm: f64,
    /// Inclinação do pino mestre, KPI [graus] (vista de frente; topo do eixo inclinado para dentro).
    pub kpi_deg: f64,
    /// Atrito da cremalheira e da coluna, medido no volante [N·m]. Atua contra o sentido em que o
    /// volante está girando (histerese). 0 = sem atrito (padrão, até ser medido no carro).
    pub rack_friction_nm: f64,

    // ---- Suspensão ----
    /// TLLTD: fração da transferência lateral de carga que passa pelo eixo dianteiro (0..1).
    pub tlltd_front: f64,
    /// Constante de tempo da transferência de carga (resposta da suspensão) [s].
    pub load_transfer_tau_s: f64,

    // ---- Pneus ----
    pub tire: TireParams,

    // ---- Aerodinâmica (opcional) ----
    /// Carro com asas/difusor. Desligado: sem downforce e arrasto `drag_cda_m2`.
    pub aero_enabled: bool,
    /// Coeficiente de sustentação negativa × área, CL·A [m²] (downforce = ½·ρ·CL·A·v²).
    pub aero_cla_m2: f64,
    /// Centro de pressão: fração da downforce no eixo dianteiro (0..1).
    pub aero_cop_front: f64,
    /// CdA com o pacote aerodinâmico [m²] (substitui `drag_cda_m2` quando a asa está ligada).
    pub aero_cda_m2: f64,

    // ---- Resistências e trem de força ----
    /// CdA [m²] (carro sem asas).
    pub drag_cda_m2: f64,
    /// Densidade do ar [kg/m³].
    pub air_density: f64,
    /// Coeficiente de resistência ao rolamento.
    pub rolling_resistance: f64,
    /// Controle de tração (desligado por padrão): limita a força motriz de cada roda traseira à
    /// aderência que SOBRA depois da força lateral (círculo de atrito). Desligado, o controle de
    /// velocidade aplica o que pedir: subir a velocidade-alvo no meio da curva pode girar o carro.
    pub traction_control: bool,
    /// Fração da aderência restante que o controle de tração libera para a força motriz (0..1).
    pub tc_margin: f64,
    /// Velocidade máxima com que o piloto gira o volante [graus/s].
    pub steer_rate_limit_deg_s: f64,
    /// Potência disponível nas rodas [kW].
    pub power_kw: f64,
    /// Fração da força de frenagem no eixo dianteiro (0..1).
    pub brake_bias_front: f64,
    /// Ganho do controle de velocidade [1/s]: F = m·kp·(v_alvo − vx).
    pub speed_kp: f64,
}

impl Default for VehicleParams {
    fn default() -> Self {
        Self {
            mass_kg: 270.0,
            front_weight_dist: 0.48,
            wheelbase_mm: 1550.0,
            track_front_mm: 1200.0,
            track_rear_mm: 1180.0,
            cg_height_mm: 280.0,
            yaw_inertia_kgm2: 110.0,

            steering_lock_deg: 135.0,
            steering_ratio: 5.0,
            ackermann_pct: 80.0,
            caster_deg: 4.5,
            caster_offset_mm: 0.0,
            scrub_radius_mm: 15.0,
            kpi_deg: 5.0,
            rack_friction_nm: 0.0,

            tlltd_front: 0.52,
            load_transfer_tau_s: 0.03,

            tire: TireParams::default(),

            aero_enabled: false,
            aero_cla_m2: 3.0,
            aero_cop_front: 0.46,
            aero_cda_m2: 1.5,

            drag_cda_m2: 1.1,
            air_density: 1.2,
            rolling_resistance: 0.015,
            traction_control: false,
            tc_margin: 0.9,
            steer_rate_limit_deg_s: 900.0,
            power_kw: 45.0,
            brake_bias_front: 0.6,
            speed_kp: 2.0,
        }
    }
}

impl VehicleParams {
    // ---- Acessores SI ----
    pub fn mass(&self) -> f64 {
        self.mass_kg
    }
    /// Entre-eixos [m].
    pub fn l(&self) -> f64 {
        self.wheelbase_mm * 1e-3
    }
    /// Distância CG → eixo dianteiro [m]. Mais peso na frente ⇒ CG mais perto do eixo dianteiro.
    pub fn a(&self) -> f64 {
        (1.0 - self.front_weight_dist) * self.l()
    }
    /// Distância CG → eixo traseiro [m].
    pub fn b(&self) -> f64 {
        self.front_weight_dist * self.l()
    }
    pub fn tf(&self) -> f64 {
        self.track_front_mm * 1e-3
    }
    pub fn tr(&self) -> f64 {
        self.track_rear_mm * 1e-3
    }
    pub fn h_cg(&self) -> f64 {
        self.cg_height_mm * 1e-3
    }
    pub fn lock_rad(&self) -> f64 {
        self.steering_lock_deg.to_radians()
    }
    /// Trail mecânico no solo [m], derivado do caster e do offset do cubo.
    pub fn trail_mech(&self) -> f64 {
        let c = self.caster_deg.to_radians();
        (self.tire.radius_mm * c.tan() - self.caster_offset_mm / c.cos()) * 1e-3
    }
    pub fn scrub(&self) -> f64 {
        self.scrub_radius_mm * 1e-3
    }
    pub fn kpi_rad(&self) -> f64 {
        self.kpi_deg.to_radians()
    }
    pub fn caster_rad(&self) -> f64 {
        self.caster_deg.to_radians()
    }

    /// Downforce total [N] na velocidade `v` [m/s] (0 com a asa desligada).
    pub fn downforce(&self, v: f64) -> f64 {
        if self.aero_enabled {
            0.5 * self.air_density * self.aero_cla_m2 * v * v
        } else {
            0.0
        }
    }

    /// CdA efetivo [m²]: com asa usa `aero_cda_m2`.
    pub fn cda(&self) -> f64 {
        if self.aero_enabled {
            self.aero_cda_m2
        } else {
            self.drag_cda_m2
        }
    }

    /// Rejeita setups fisicamente absurdos antes de chegarem ao integrador.
    pub fn validate(&self) -> Result<(), String> {
        fn faixa(nome: &str, v: f64, lo: f64, hi: f64) -> Result<(), String> {
            if v.is_finite() && v >= lo && v <= hi {
                Ok(())
            } else {
                Err(format!("{nome} = {v} fora da faixa [{lo}, {hi}]"))
            }
        }
        faixa("mass_kg", self.mass_kg, 100.0, 600.0)?;
        faixa("front_weight_dist", self.front_weight_dist, 0.3, 0.7)?;
        faixa("wheelbase_mm", self.wheelbase_mm, 1000.0, 3000.0)?;
        faixa("track_front_mm", self.track_front_mm, 800.0, 2000.0)?;
        faixa("track_rear_mm", self.track_rear_mm, 800.0, 2000.0)?;
        faixa("cg_height_mm", self.cg_height_mm, 100.0, 600.0)?;
        faixa("yaw_inertia_kgm2", self.yaw_inertia_kgm2, 20.0, 600.0)?;
        faixa("steering_lock_deg", self.steering_lock_deg, 30.0, 720.0)?;
        faixa("steering_ratio", self.steering_ratio, 1.0, 30.0)?;
        faixa("ackermann_pct", self.ackermann_pct, -100.0, 200.0)?;
        faixa("caster_deg", self.caster_deg, 0.0, 15.0)?;
        faixa("caster_offset_mm", self.caster_offset_mm, -30.0, 60.0)?;
        if !(-0.02..=0.08).contains(&self.trail_mech()) {
            return Err(format!(
                "trail mecânico resultante = {:.1} mm fora de [−20, 80] (caster/offset incoerentes)",
                self.trail_mech() * 1e3
            ));
        }
        faixa("scrub_radius_mm", self.scrub_radius_mm, -60.0, 100.0)?;
        faixa("kpi_deg", self.kpi_deg, 0.0, 20.0)?;
        faixa("rack_friction_nm", self.rack_friction_nm, 0.0, 20.0)?;
        faixa("aero_cla_m2", self.aero_cla_m2, 0.0, 10.0)?;
        faixa("aero_cop_front", self.aero_cop_front, 0.1, 0.9)?;
        faixa("aero_cda_m2", self.aero_cda_m2, 0.0, 5.0)?;
        faixa("tlltd_front", self.tlltd_front, 0.0, 1.0)?;
        faixa("load_transfer_tau_s", self.load_transfer_tau_s, 0.005, 0.5)?;
        faixa("drag_cda_m2", self.drag_cda_m2, 0.0, 5.0)?;
        faixa("air_density", self.air_density, 0.5, 2.0)?;
        faixa("rolling_resistance", self.rolling_resistance, 0.0, 0.1)?;
        faixa("power_kw", self.power_kw, 1.0, 300.0)?;
        faixa("brake_bias_front", self.brake_bias_front, 0.0, 1.0)?;
        faixa("speed_kp", self.speed_kp, 0.1, 20.0)?;
        faixa("tc_margin", self.tc_margin, 0.1, 1.0)?;
        faixa("steer_rate_limit_deg_s", self.steer_rate_limit_deg_s, 50.0, 5000.0)?;
        let t = &self.tire;
        faixa("tire.fz0_n", t.fz0_n, 200.0, 3000.0)?;
        faixa("tire.mu_peak", t.mu_peak, 0.5, 3.0)?;
        faixa("tire.mu_load_slope", t.mu_load_slope, -1e-3, 0.0)?;
        faixa("tire.shape_c", t.shape_c, 1.05, 2.5)?;
        faixa("tire.curvature_e", t.curvature_e, -5.0, 1.0)?;
        faixa("tire.cs_c1", t.cs_c1, 5.0, 100.0)?;
        faixa("tire.cs_c2", t.cs_c2, 0.3, 10.0)?;
        faixa("tire.pneumatic_trail0_mm", t.pneumatic_trail0_mm, 0.0, 100.0)?;
        faixa("tire.trail_zero_alpha_deg", t.trail_zero_alpha_deg, 2.0, 30.0)?;
        faixa("tire.radius_mm", t.radius_mm, 150.0, 400.0)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_sao_validos() {
        VehicleParams::default().validate().unwrap();
    }

    #[test]
    fn cg_fica_mais_perto_do_eixo_mais_pesado() {
        let p = VehicleParams::default(); // 48% na frente
        assert!(p.a() > p.b(), "48% na frente => CG mais perto do eixo traseiro");
        assert!((p.a() + p.b() - p.l()).abs() < 1e-12);
        // Carga estática no eixo dianteiro = m·g·b/L deve ser 48% do peso.
        assert!((p.b() / p.l() - 0.48).abs() < 1e-12);
    }

    #[test]
    fn trail_mecanico_vem_do_caster_e_do_offset() {
        let mut p = VehicleParams::default();
        // 228,6·tan(4,5°) = 17,99 mm
        assert!((p.trail_mech() * 1e3 - 17.99).abs() < 0.05, "{}", p.trail_mech() * 1e3);
        let t0 = p.trail_mech();
        p.caster_deg = 7.0;
        assert!(p.trail_mech() > t0, "mais caster ⇒ mais trail");
        p.caster_offset_mm = 10.0;
        let esperado = 228.6 * 7f64.to_radians().tan() - 10.0 / 7f64.to_radians().cos();
        assert!((p.trail_mech() * 1e3 - esperado).abs() < 1e-9);
    }

    #[test]
    fn validate_rejeita_absurdos() {
        let mut p = VehicleParams::default();
        p.mass_kg = -1.0;
        assert!(p.validate().is_err());
        let mut p = VehicleParams::default();
        p.tlltd_front = f64::NAN;
        assert!(p.validate().is_err());
    }

    #[test]
    fn json_parcial_usa_defaults() {
        let p: VehicleParams = serde_json::from_str(r#"{"ackermann_pct": 50.0}"#).unwrap();
        assert_eq!(p.ackermann_pct, 50.0);
        assert_eq!(p.mass_kg, 270.0);
    }
}

/// Geometria das provas. Não é carro, mas é salva junto no arquivo de setup para que uma
/// comparação seja reproduzível.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct ManeuverParams {
    /// Raio da trajetória do Skidpad [m] (linha média entre os círculos de cones).
    pub skidpad_radius_m: f64,
    /// Largura da pista do Skidpad [m] (distância entre o círculo interno e o externo de cones).
    pub skidpad_width_m: f64,
    /// Espaçamento entre cones do slalom [m].
    pub slalom_spacing_m: f64,
    /// Deslocamento lateral da trajetória em relação à linha dos cones [m].
    pub slalom_amp_m: f64,
    /// Número de cones do slalom.
    pub slalom_cones: usize,
}

impl Default for ManeuverParams {
    fn default() -> Self {
        // FSAE: círculos de 15,25 m (interno) e 21,25 m (externo) ⇒ linha média de 18,25 m.
        Self { skidpad_radius_m: 9.125, skidpad_width_m: 3.0, slalom_spacing_m: 9.0, slalom_amp_m: 1.5, slalom_cones: 8 }
    }
}

impl ManeuverParams {
    pub fn validate(&self) -> Result<(), String> {
        let faixa = |nome: &str, v: f64, lo: f64, hi: f64| {
            if v.is_finite() && (lo..=hi).contains(&v) {
                Ok(())
            } else {
                Err(format!("{nome} = {v} fora da faixa [{lo}, {hi}]"))
            }
        };
        faixa("skidpad_radius_m", self.skidpad_radius_m, 3.0, 50.0)?;
        faixa("skidpad_width_m", self.skidpad_width_m, 1.0, 10.0)?;
        faixa("slalom_spacing_m", self.slalom_spacing_m, 3.0, 30.0)?;
        faixa("slalom_amp_m", self.slalom_amp_m, 0.2, 5.0)?;
        faixa("slalom_cones", self.slalom_cones as f64, 2.0, 40.0)?;
        if self.slalom_amp_m >= self.slalom_spacing_m / 2.0 {
            return Err("slalom_amp_m precisa ser menor que metade do espaçamento".into());
        }
        Ok(())
    }
}
