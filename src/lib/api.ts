// Camada fina sobre o IPC do Tauri. Os nomes dos argumentos em camelCase são convertidos
// automaticamente para snake_case no lado Rust.
import { invoke } from '@tauri-apps/api/core';
import { listen, type UnlistenFn } from '@tauri-apps/api/event';
import type { AnalysisConfig, AnalysisReport, ManeuverParams, VehicleParams, VehicleState } from '../types/telemetry';

export interface SetupEntry {
  name: string;
  file: string;
  saved_at: string;
}

export const api = {
  getParams: () => invoke<VehicleParams>('get_params'),
  /** Rejeita com uma string em pt-BR se algum valor for fisicamente inválido. */
  setParams: (params: VehicleParams) => invoke<void>('set_params', { params }),
  setInputs: (steeringWheelDeg: number, targetSpeedKmh: number) =>
    invoke<void>('set_inputs', { steeringWheelDeg, targetSpeedKmh }),
  reset: (speedKmh?: number) => invoke<void>('reset_simulation', { speedKmh }),
  setRunning: (running: boolean) => invoke<void>('set_running', { running }),
  /** mode: "manual" | "skidpad" | "slalom". Devolve a prévia do caminho de referência. */
  setDriver: (mode: string, maneuver: ManeuverParams) =>
    invoke<[number, number][]>('set_driver', { mode, maneuver }),
  /** Bateria de análise (rampa ISO 4138 + degraus ISO 7401) para um setup qualquer. */
  runAnalysis: (params: VehicleParams, maneuver: ManeuverParams, config: AnalysisConfig) =>
    invoke<AnalysisReport>('run_analysis', { params, maneuver, config }),
  /** Grava o JSON do setup em Downloads; devolve o caminho. */
  saveSetup: (name: string, content: string) => invoke<string>('save_setup', { name, content }),
  /** Setups salvos em Downloads, do mais recente ao mais antigo. */
  listSetups: () => invoke<SetupEntry[]>('list_setups'),
  /** JSON de um setup listado por listSetups. */
  loadSetup: (file: string) => invoke<string>('load_setup', { file }),
  /** Uma curva Fy×α ([α em °, Fy em N]) para cada carga vertical pedida. */
  getTireCurves: (fz: number[]) => invoke<[number, number][][]>('get_tire_curves', { fz }),
  /** Salva a corrida atual em CSV na pasta Downloads; devolve o caminho. */
  exportCsv: () => invoke<string>('export_csv'),
};

export function onTelemetry(cb: (s: VehicleState) => void): Promise<UnlistenFn> {
  return listen<VehicleState>('telemetry-tick', (e) => cb(e.payload));
}
