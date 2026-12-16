//! ApexFSAE — núcleo de física + ponte IPC com o frontend (Tauri v2).
//!
//! - `vehicle` e `sim`: física pura, sempre compilados (testáveis sem Tauri).
//! - `desktop` (feature padrão): thread de simulação a 1000 Hz, evento `telemetry-tick` a 60 Hz
//!   e comandos Tauri para o frontend.

pub mod sim;
pub mod vehicle;

#[cfg(feature = "desktop")]
pub use desktop::run;

#[cfg(feature = "desktop")]
mod desktop {
    use std::sync::{Arc, Mutex, MutexGuard};
    use std::thread;
    use std::time::{Duration, Instant};

    use tauri::{AppHandle, Emitter, State};

    use crate::sim::{Simulator, VehicleState, DT};
    use crate::vehicle::params::VehicleParams;

    /// Velocidade inicial/alvo ao abrir e ao resetar [km/h].
    const DEFAULT_SPEED_KMH: f64 = 30.0;
    /// Taxa de emissão de telemetria para o frontend.
    const EMIT_PERIOD: Duration = Duration::from_micros(16_667); // 60 Hz
    /// Se a thread atrasar mais que isto (janela arrastada, laptop dormindo), a simulação
    /// desacelera em vez de tentar recuperar centenas de passos de uma vez.
    const MAX_CATCHUP_S: f64 = 0.05;

    struct Shared {
        sim: Simulator,
        running: bool,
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
        h.lock().sim.reset(v);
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
                loop {
                    let now = Instant::now();
                    let elapsed = now.duration_since(last).as_secs_f64().min(MAX_CATCHUP_S);
                    last = now;

                    let frame: Option<VehicleState> = {
                        let mut g = shared.lock().unwrap_or_else(|e| e.into_inner());
                        if g.running {
                            acc += elapsed;
                            while acc >= DT {
                                g.sim.step(DT);
                                acc -= DT;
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
                get_state
            ])
            .run(tauri::generate_context!())
            .expect("erro ao executar o ApexFSAE");
    }
}
