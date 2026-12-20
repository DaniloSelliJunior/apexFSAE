import type { TrackId } from '../lib/tracks';

interface Props {
  track: TrackId;
  onTrack: (t: TrackId) => void;
  slalomSpacing: number;
  onSlalomSpacing: (m: number) => void;
  targetSpeed: number;
  onTargetSpeed: (kmh: number) => void;
  running: boolean;
  onRunning: (r: boolean) => void;
  autoCenter: boolean;
  onAutoCenter: (v: boolean) => void;
  follow: boolean;
  onFollow: (v: boolean) => void;
  onReset: () => void;
  pilot: boolean;
  onPilot: (v: boolean) => void;
  onExport: () => void;
  exportMsg: string | null;
}

const TRACKS: { id: TrackId; label: string }[] = [
  { id: 'skidpad', label: 'Skidpad' },
  { id: 'slalom', label: 'Slalom' },
  { id: 'free', label: 'Livre' },
];

const btn =
  'rounded border border-slate-700 bg-slate-800/70 px-3 py-1.5 text-xs text-slate-200 hover:bg-slate-700 active:bg-slate-600';

export function PlaybackBar(p: Props) {
  return (
    <div className="flex flex-wrap items-center gap-x-5 gap-y-2 border-t border-slate-800 bg-[var(--surface)] px-4 py-2.5 text-xs text-slate-300">
      <div className="flex items-center gap-1">
        {TRACKS.map((t) => (
          <button
            key={t.id}
            onClick={() => p.onTrack(t.id)}
            className={`rounded px-3 py-1.5 ${
              p.track === t.id ? 'bg-sky-600 text-white' : 'bg-slate-800/70 text-slate-300 hover:bg-slate-700'
            }`}
          >
            {t.label}
          </button>
        ))}
      </div>

      {p.track === 'slalom' && (
        <label className="flex items-center gap-2">
          Espaçamento
          <select
            value={[9, 10, 12].includes(p.slalomSpacing) ? p.slalomSpacing : 'custom'}
            onChange={(e) => e.target.value !== 'custom' && p.onSlalomSpacing(Number(e.target.value))}
            className="rounded border border-slate-700 bg-slate-800 px-2 py-1 text-slate-100 "
          >
            <option value={9}>9 m</option>
            <option value={10}>10 m</option>
            <option value={12}>12 m</option>
            {![9, 10, 12].includes(p.slalomSpacing) && <option value="custom">{p.slalomSpacing} m</option>}
          </select>
        </label>
      )}

      <label className="flex items-center gap-2">
        Velocidade-alvo
        <input
          type="range"
          min={0}
          max={80}
          step={1}
          value={p.targetSpeed}
          onChange={(e) => p.onTargetSpeed(Number(e.target.value))}
          className="w-40 accent-sky-500"
        />
        <span className="w-16 tabular-nums text-slate-100">{p.targetSpeed} km/h</span>
      </label>

      <div className="flex items-center gap-2">
        <button className={btn} onClick={p.onReset}>
          Resetar
        </button>
        <button className={btn} onClick={() => p.onRunning(!p.running)}>
          {p.running ? 'Pausar' : 'Iniciar'}
        </button>
      </div>

      <label className="flex items-center gap-1.5">
        <input type="checkbox" checked={p.autoCenter} onChange={(e) => p.onAutoCenter(e.target.checked)} />
        Centralizar ao soltar
      </label>
      <label className="flex items-center gap-1.5">
        <input type="checkbox" checked={p.follow} onChange={(e) => p.onFollow(e.target.checked)} />
        Seguir carro
      </label>

      <div className="ml-auto flex items-center gap-2">
        {p.exportMsg && <span className="max-w-[320px] truncate text-[11px] text-emerald-400" title={p.exportMsg}>{p.exportMsg}</span>}
        <button className={btn} onClick={p.onExport} title="Salva a corrida atual em CSV na pasta Downloads">
          Exportar CSV
        </button>
        <button
          onClick={() => p.onPilot(!p.pilot)}
          disabled={p.track === 'free'}
          title={p.track === 'free' ? 'Escolha Skidpad ou Slalom para usar o piloto' : 'Piloto automático (Pure Pursuit): segue a linha da prova sozinho'}
          className={`rounded px-3 py-1.5 text-xs disabled:cursor-not-allowed disabled:opacity-40 ${
            p.pilot ? 'bg-cyan-600 text-white' : 'border border-slate-700 bg-slate-800/70 text-slate-200 hover:bg-slate-700'
          }`}
        >
          Piloto automático: {p.pilot ? 'ligado' : 'desligado'}
        </button>
      </div>
    </div>
  );
}
