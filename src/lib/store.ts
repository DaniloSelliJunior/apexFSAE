// Buffer de telemetria FORA do React: o evento chega a 60 Hz e re-renderizar a árvore a cada
// tick seria desperdício. Canvas e gráficos leem daqui dentro do próprio requestAnimationFrame.
import type { VehicleState } from '../types/telemetry';
import { WHEEL } from '../types/telemetry';

/** Janela de histórico dos gráficos [s]. */
export const WINDOW_S = 10;
const TRAIL_MAX = 3000;
const TRAIL_DT = 0.05;

export interface History {
  t: number[];
  torque: number[];
  ay: number[];
  yawRate: number[];
  alphaF: number[];
  alphaR: number[];
}

const emptyHistory = (): History => ({ t: [], torque: [], ay: [], yawRate: [], alphaF: [], alphaR: [] });

class TelemetryStore {
  latest: VehicleState | null = null;
  hist: History = emptyHistory();
  /** Rastro da trajetória do CG [m]. */
  trail: [number, number][] = [];
  private lastTrailT = -Infinity;

  push(s: VehicleState) {
    const prev = this.latest;
    // Reset da simulação (o tempo voltou): descarta histórico e rastro.
    if (prev && s.t < prev.t - 1e-6) this.clear();
    // Em pausa o backend segue emitindo o mesmo instante: só atualiza a foto.
    if (prev && s.t === prev.t) {
      this.latest = s;
      return;
    }
    this.latest = s;

    const h = this.hist;
    const w = s.wheels;
    h.t.push(s.t);
    h.torque.push(s.steering_torque_nm);
    h.ay.push(s.ay_g);
    h.yawRate.push(s.yaw_rate_deg_s);
    h.alphaF.push(0.5 * (w[WHEEL.FL].alpha_deg + w[WHEEL.FR].alpha_deg));
    h.alphaR.push(0.5 * (w[WHEEL.RL].alpha_deg + w[WHEEL.RR].alpha_deg));

    let drop = 0;
    while (drop < h.t.length - 1 && s.t - h.t[drop] > WINDOW_S) drop++;
    if (drop > 0) for (const k of Object.keys(h) as (keyof History)[]) h[k].splice(0, drop);

    if (s.t - this.lastTrailT >= TRAIL_DT) {
      this.lastTrailT = s.t;
      this.trail.push([s.x, s.y]);
      if (this.trail.length > TRAIL_MAX) this.trail.splice(0, this.trail.length - TRAIL_MAX);
    }
  }

  clear() {
    this.hist = emptyHistory();
    this.trail = [];
    this.lastTrailT = -Infinity;
  }
}

export const store = new TelemetryStore();
