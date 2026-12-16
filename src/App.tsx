import { useCallback, useEffect, useRef, useState } from 'react';
import type { VehicleParams } from './types/telemetry';
import { api, onTelemetry } from './lib/api';
import { store } from './lib/store';
import type { TrackId } from './lib/tracks';
import { useSteering } from './hooks/useSteering';
import { SetupPanel } from './components/SetupPanel';
import { TrackCanvas } from './components/TrackCanvas';
import { TelemetryDeck } from './components/TelemetryDeck';
import { PlaybackBar } from './components/PlaybackBar';

const DEFAULT_SPEED_KMH = 30;

export default function App() {
  const [params, setParams] = useState<VehicleParams | null>(null);
  const defaults = useRef<VehicleParams | null>(null);
  const [paramError, setParamError] = useState<string | null>(null);
  const [fatal, setFatal] = useState<string | null>(null);

  const [track, setTrack] = useState<TrackId>('skidpad');
  const [slalomSpacing, setSlalomSpacing] = useState(9);
  const [targetSpeed, setTargetSpeed] = useState(DEFAULT_SPEED_KMH);
  const [running, setRunning] = useState(false);
  const [autoCenter, setAutoCenter] = useState(true);
  const [follow, setFollow] = useState(true);
  const [pilot, setPilot] = useState(false);
  const [refPath, setRefPath] = useState<[number, number][]>([]);
  const [exportMsg, setExportMsg] = useState<string | null>(null);

  const steering = useSteering(params?.steering_lock_deg ?? 135, autoCenter, DEFAULT_SPEED_KMH);

  // Telemetria → buffer fora do React.
  useEffect(() => {
    let un: (() => void) | undefined;
    let cancelled = false;
    onTelemetry((s) => store.push(s)).then(
      (f) => (cancelled ? f() : (un = f)),
      (e) => setFatal(String(e)),
    );
    return () => {
      cancelled = true;
      un?.();
    };
  }, []);

  // A simulação nasce rodando no Rust; o React monta ~segundos depois e o carro já teria saído de
  // cena. Começa pausado, na origem, e o usuário aperta "Iniciar".
  useEffect(() => {
    api
      .setRunning(false)
      .then(() => api.reset(DEFAULT_SPEED_KMH))
      .catch(() => {});
  }, []);

  // Setup inicial vindo do Rust (a fonte da verdade dos defaults).
  useEffect(() => {
    api.getParams().then(
      (p) => {
        defaults.current = p;
        setParams(p);
      },
      () =>
        setFatal('Não foi possível falar com o backend. Abra o ApexFSAE pelo Tauri (npm run tauri dev), não pelo navegador.'),
    );
  }, []);

  // Piloto: troca o modo no Rust e recebe de volta a prévia do caminho de referência.
  useEffect(() => {
    const mode = pilot && track !== 'free' ? track : 'manual';
    api.setDriver(mode, slalomSpacing).then(setRefPath, () => setRefPath([]));
  }, [pilot, track, slalomSpacing]);

  // Setup → Rust, com debounce (um slider arrastado gera dezenas de eventos).
  const timer = useRef<number>();
  const onParams = useCallback((next: VehicleParams) => {
    setParams(next);
    window.clearTimeout(timer.current);
    timer.current = window.setTimeout(() => {
      api.setParams(next).then(
        () => setParamError(null),
        (e) => setParamError(String(e)),
      );
    }, 60);
  }, []);

  const onRestore = useCallback(() => {
    if (defaults.current) onParams(structuredClone(defaults.current));
  }, [onParams]);

  const onTargetSpeed = (kmh: number) => {
    setTargetSpeed(kmh);
    steering.setSpeed(kmh);
  };
  const onRunning = (r: boolean) => {
    setRunning(r);
    api.setRunning(r);
  };
  const onReset = () => {
    setRunning(false); // reposiciona e espera: o usuário decide quando largar
    api.setRunning(false).then(() => {
      store.clear();
      return steering.reset();
    });
  };

  const onExport = () => {
    api.exportCsv().then(
      (path) => setExportMsg(`Salvo em ${path}`),
      (e) => setExportMsg(`Erro: ${String(e)}`),
    );
    window.setTimeout(() => setExportMsg(null), 10000);
  };

  return (
    <div className="grid h-screen grid-cols-[300px_minmax(0,1fr)_400px] bg-[#0a0e13] text-slate-200">
      <aside className="min-h-0 border-r border-slate-800 bg-[#0d131a]">
        <SetupPanel params={params} onChange={onParams} onRestore={onRestore} error={paramError} />
      </aside>

      <main className="flex min-h-0 min-w-0 flex-col">
        <header className="flex items-center gap-3 border-b border-slate-800 bg-[#0d131a] px-4 py-2.5">
          <h1 className="text-sm font-bold tracking-[0.2em] text-sky-400">APEX FSAE</h1>
          <span className="text-xs text-slate-500">simulador de direção e dinâmica lateral</span>
        </header>
        {fatal && <div className="border-b border-red-900/50 bg-red-950/40 px-4 py-2 text-xs text-red-300">{fatal}</div>}
        <div className="min-h-0 flex-1">
          <TrackCanvas params={params} track={track} slalomSpacing={slalomSpacing} follow={follow} refPath={refPath} steering={steering} />
        </div>
        <PlaybackBar
          track={track}
          onTrack={(t) => {
            setTrack(t);
            onReset();
          }}
          slalomSpacing={slalomSpacing}
          onSlalomSpacing={setSlalomSpacing}
          targetSpeed={targetSpeed}
          onTargetSpeed={onTargetSpeed}
          running={running}
          onRunning={onRunning}
          autoCenter={autoCenter}
          onAutoCenter={setAutoCenter}
          follow={follow}
          onFollow={setFollow}
          onReset={onReset}
          pilot={pilot}
          onPilot={setPilot}
          onExport={onExport}
          exportMsg={exportMsg}
        />
      </main>

      <aside className="min-h-0 border-l border-slate-800 bg-[#0d131a]">
        <TelemetryDeck />
      </aside>
    </div>
  );
}
