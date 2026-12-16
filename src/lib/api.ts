// Camada fina sobre o IPC do Tauri. Os nomes dos argumentos em camelCase são convertidos
// automaticamente para snake_case no lado Rust.
import { invoke } from '@tauri-apps/api/core';
import { listen, type UnlistenFn } from '@tauri-apps/api/event';
import type { VehicleParams, VehicleState } from '../types/telemetry';

export const api = {
  getParams: () => invoke<VehicleParams>('get_params'),
  /** Rejeita com uma string em pt-BR se algum valor for fisicamente inválido. */
  setParams: (params: VehicleParams) => invoke<void>('set_params', { params }),
  setInputs: (steeringWheelDeg: number, targetSpeedKmh: number) =>
    invoke<void>('set_inputs', { steeringWheelDeg, targetSpeedKmh }),
  reset: (speedKmh?: number) => invoke<void>('reset_simulation', { speedKmh }),
  setRunning: (running: boolean) => invoke<void>('set_running', { running }),
};

export function onTelemetry(cb: (s: VehicleState) => void): Promise<UnlistenFn> {
  return listen<VehicleState>('telemetry-tick', (e) => cb(e.payload));
}
