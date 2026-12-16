//! ApexFSAE — núcleo de física + ponte IPC com o frontend (Tauri v2).
//!
//! - `vehicle` e `sim`: física pura, sempre compilados (testáveis sem Tauri).
//! - `desktop` (feature padrão): thread de simulação a 1000 Hz, evento `telemetry-tick` a 60 Hz
//!   e comandos Tauri para o frontend.

pub mod controllers;
pub mod sim;
pub mod telemetry;
pub mod vehicle;

#[cfg(feature = "desktop")]
pub use desktop::run;

#[cfg(feature = "desktop")]
mod desktop {
    use std::sync::{Arc, Mutex, MutexGuard};
    use std::thread;
    use std::time::{Duration, Instant};

    use tauri::{AppHandle, Emitter, Manager, State};

    use crate::sim::{Simulator, VehicleState, DT};
    use crate::telemetry::recorder::Recorder;
    use crate::vehicle::params::VehicleParams;
    use crate::vehicle::tires;

    /// Velocidade inicial/alvo ao abrir e ao resetar [km/h].
    const DEFAULT_SPEED_KMH: f64 = 30.0;
    /// Taxa de emissão de telemetria para o frontend.
    const EMIT_PERIOD: Duration = Duration::from_micros(16_667); // 60 Hz
    /// Se a thread atrasar mais que isto (janela arrastada, laptop dormindo), a simulação
    /// desacelera em vez de tentar recuperar centenas de passos de uma vez.
    const MAX_CATCHUP_S: f64 = 0.05;
    /// Grava 1 amostra a cada 10 passos de física (100 Hz de tempo de simulação).
    const RECORD_EVERY_STEPS: u64 = 10;

    struct Shared {
        sim: Simulator,
        running: bool,
        rec: Recorder,
    }

    /// Estado compartilhado entre a thread de física e os comandos Tauri.
    struct SimHandle(Arc<Mutex<Shared>>);

    impl SimHandle {
        /// Um panic em outra thread não deve derrubar a UI: recupera o lock envenenado.
        fn lock(&self) -> MutexGuard<'_, Shared> {
            self.0.lock().unwrap_or_else(|e| e.into_inner())
        }
    }

    // ------------------------------------------------------------------ comandos

    /// Setup atual do veículo.
    #[tauri::command]
    fn get_params(h: State<'_, SimHandle>) -> VehicleParams {
        h.lock().sim.params().clone()
    }

    /// Aplica um novo setup em tempo real. Devolve erro (pt-BR) se algum valor for inválido.
    #[tauri::command]
    fn set_params(h: State<'_, SimHandle>, params: VehicleParams) -> Result<(), String> {
        h.lock().sim.set_params(params)
    }

    /// Entradas do piloto: volante [graus, + = esquerda] e velocidade-alvo [km/h].
    #[tauri::command]
    fn set_inputs(h: State<'_, SimHandle>, steering_wheel_deg: f64, target_speed_kmh: f64) {
        h.lock().sim.set_inputs(steering_wheel_deg, target_speed_kmh);
    }

    /// Reposiciona o carro na origem, em reta, à velocidade dada [km/h].
    #[tauri::command]
    fn reset_simulation(h: State<'_, SimHandle>, speed_kmh: Option<f64>) {
        let v = speed_kmh.unwrap_or(DEFAULT_SPEED_KMH) / 3.6;
        let mut g = h.lock();
        g.sim.reset(v);
        g.rec.clear(); // a gravação é sempre da corrida atual
    }

    /// Quem dirige: "manual", "skidpad" ou "slalom" (com espaçamento em metros).
    /// Devolve a prévia do caminho de referência como lista de [x, y] (vazia no manual).
    #[tauri::command]
    fn set_driver(
        h: State<'_, SimHandle>,
        mode: String,
        slalom_spacing_m: Option<f64>,
    ) -> Result<Vec<[f64; 2]>, String> {
        h.lock().sim.set_driver(&mode, slalom_spacing_m.unwrap_or(9.0))
    }

    /// Curvas Fy×α (α em graus, Fy em N) para cada carga vertical pedida.
    #[tauri::command]
    fn get_tire_curves(h: State<'_, SimHandle>, fz: Vec<f64>) -> Vec<Vec<[f64; 2]>> {
        let g = h.lock();
        let t = &g.sim.params().tire;
        fz.iter().take(8).map(|&f| tires::fy_curve(t, f, 25.0, 101)).collect()
    }

    /// Salva a corrida atual em CSV na pasta Downloads e devolve o caminho do arquivo.
    #[tauri::command]
    fn export_csv(app: AppHandle, h: State<'_, SimHandle>) -> Result<String, String> {
        let csv = {
            let g = h.lock();
            if g.rec.is_empty() {
                return Err("Nada gravado ainda: aperte Iniciar e dirija um pouco.".into());
            }
            g.rec.to_csv()
        };
        let dir = app
            .path()
            .download_dir()
            .or_else(|_| app.path().home_dir())
            .map_err(|e| format!("Não achei a pasta Downloads: {e}"))?;
        let ts = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let path = dir.join(format!("apexfsae_{ts}.csv"));
        std::fs::write(&path, csv).map_err(|e| format!("Falha ao salvar {}: {e}", path.display()))?;
        Ok(path.display().to_string())
    }

    /// Pausa/retoma a física (a telemetria continua sendo emitida).
    #[tauri::command]
    fn set_running(h: State<'_, SimHandle>, running: bool) {
        h.lock().running = running;
    }

    /// Foto imediata do estado (útil para inicializar a UI antes do primeiro tick).
    #[tauri::command]
    fn get_state(h: State<'_, SimHandle>) -> VehicleState {
        h.lock().sim.snapshot()
    }

    // ------------------------------------------------------------------ loop de física

    /// Thread de simulação.
    ///
    /// A física avança em passos fixos de 1 ms, mas o relógio é o tempo real medido por
    /// `Instant`, com acumulador: se o SO dormir mais que 1 ms (no Windows `sleep` costuma
    /// granular em ~15 ms) a thread executa vários passos de uma vez ao acordar. Assim a
    /// simulação continua em tempo real e a média de passos continua 1000/s.
    fn spawn_sim_thread(app: AppHandle, shared: Arc<Mutex<Shared>>) {
        thread::Builder::new()
            .name("apex-physics".into())
            .spawn(move || {
                let mut last = Instant::now();
                let mut next_emit = last;
                let mut acc = 0.0_f64;
                let mut steps: u64 = 0;
                loop {
                    let now = Instant::now();
                    let elapsed = now.duration_since(last).as_secs_f64().min(MAX_CATCHUP_S);
                    last = now;

                    let frame: Option<VehicleState> = {
                        let mut guard = shared.lock().unwrap_or_else(|e| e.into_inner());
                        let g = &mut *guard; // empréstimos disjuntos de g.sim e g.rec
                        if g.running {
                            acc += elapsed;
                            while acc >= DT {
                                g.sim.step(DT);
                                acc -= DT;
                                steps += 1;
                                if steps % RECORD_EVERY_STEPS == 0 {
                                    g.rec.push(g.sim.snapshot());
                                }
                            }
                        } else {
                            acc = 0.0;
                        }
                        if now >= next_emit {
                            Some(g.sim.snapshot())
                        } else {
                            None
                        }
                    };

                    if let Some(state) = frame {
                        // Falha de emissão = janela fechando; não é motivo para parar a thread.
                        let _ = app.emit("telemetry-tick", &state);
                        next_emit += EMIT_PERIOD;
                        if next_emit < now {
                            next_emit = now + EMIT_PERIOD; // ficou muito atrasado: ressincroniza
                        }
                    }

                    thread::sleep(Duration::from_micros(500));
                }
            })
            .expect("falha ao criar a thread de física");
    }

    pub fn run() {
        let v0 = DEFAULT_SPEED_KMH / 3.6;
        let shared = Arc::new(Mutex::new(Shared {
            sim: Simulator::new(VehicleParams::default(), v0),
            running: true,
            rec: Recorder::new(),
        }));

        let for_thread = Arc::clone(&shared);
        tauri::Builder::default()
            .manage(SimHandle(shared))
            .setup(move |app| {
                spawn_sim_thread(app.handle().clone(), for_thread);
                Ok(())
            })
            .invoke_handler(tauri::generate_handler![
                get_params,
                set_params,
                set_inputs,
                reset_simulation,
                set_running,
                get_state,
                set_driver,
                get_tire_curves,
                export_csv
            ])
            .run(tauri::generate_context!())
            .expect("erro ao executar o ApexFSAE");
    }
}
