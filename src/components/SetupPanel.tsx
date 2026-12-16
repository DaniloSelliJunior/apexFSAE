import type { VehicleParams } from '../types/telemetry';

interface Field {
  /** Caminho no objeto, ex.: "ackermann_pct" ou "tire.mu_peak". */
  path: string;
  label: string;
  unit: string;
  min: number;
  max: number;
  step: number;
  /** Fator entre o valor guardado e o exibido (ex.: 0,48 → 48 %). */
  scale?: number;
  decimals?: number;
}

const GROUPS: { title: string; fields: Field[] }[] = [
  {
    title: 'Direção',
    fields: [
      { path: 'steering_lock_deg', label: 'Curso do volante (cada lado)', unit: '°', min: 90, max: 270, step: 5 },
      { path: 'steering_ratio', label: 'Steering ratio', unit: ':1', min: 3, max: 9, step: 0.1, decimals: 1 },
      { path: 'ackermann_pct', label: 'Ackermann', unit: '%', min: -50, max: 150, step: 5 },
      { path: 'caster_deg', label: 'Caster', unit: '°', min: 0, max: 10, step: 0.5, decimals: 1 },
      { path: 'caster_offset_mm', label: 'Offset do cubo (caster offset)', unit: 'mm', min: -10, max: 40, step: 1 },
      { path: 'scrub_radius_mm', label: 'Scrub radius', unit: 'mm', min: -20, max: 50, step: 1 },
    ],
  },
  {
    title: 'Suspensão',
    fields: [
      { path: 'tlltd_front', label: 'TLLTD dianteiro', unit: '%', min: 30, max: 70, step: 1, scale: 100 },
    ],
  },
  {
    title: 'Massa e geometria',
    fields: [
      { path: 'mass_kg', label: 'Massa com piloto', unit: 'kg', min: 200, max: 400, step: 5 },
      { path: 'front_weight_dist', label: 'Peso na frente', unit: '%', min: 40, max: 60, step: 0.5, scale: 100, decimals: 1 },
      { path: 'cg_height_mm', label: 'Altura do CG', unit: 'mm', min: 200, max: 400, step: 5 },
      { path: 'wheelbase_mm', label: 'Entre-eixos', unit: 'mm', min: 1500, max: 1800, step: 10 },
      { path: 'track_front_mm', label: 'Bitola dianteira', unit: 'mm', min: 1100, max: 1300, step: 10 },
      { path: 'track_rear_mm', label: 'Bitola traseira', unit: 'mm', min: 1050, max: 1250, step: 10 },
      { path: 'yaw_inertia_kgm2', label: 'Inércia em guinada Iz', unit: 'kg·m²', min: 80, max: 160, step: 5 },
    ],
  },
  {
    title: 'Pneu (Pacejka)',
    fields: [
      { path: 'tire.mu_peak', label: 'μ de pico', unit: '', min: 1, max: 2, step: 0.01, decimals: 2 },
      { path: 'tire.pneumatic_trail0_mm', label: 'Trail pneumático', unit: 'mm', min: 0, max: 60, step: 1 },
    ],
  },
];

const getPath = (p: VehicleParams, path: string): number =>
  path.split('.').reduce<unknown>((o, k) => (o as Record<string, unknown>)[k], p) as number;

function setPath(p: VehicleParams, path: string, value: number): VehicleParams {
  const next = structuredClone(p);
  const keys = path.split('.');
  let o = next as unknown as Record<string, unknown>;
  for (const k of keys.slice(0, -1)) o = o[k] as Record<string, unknown>;
  o[keys[keys.length - 1]] = value;
  return next;
}

interface Props {
  params: VehicleParams | null;
  onChange: (next: VehicleParams) => void;
  onRestore: () => void;
  error: string | null;
}

export function SetupPanel({ params, onChange, onRestore, error }: Props) {
  if (!params) {
    return <div className="p-4 text-sm text-slate-500">Carregando setup…</div>;
  }
  // Mesmo cálculo de VehicleParams::trail_mech() no Rust: t = R·tan(caster) − offset/cos(caster).
  const casterRad = (params.caster_deg * Math.PI) / 180;
  const mechTrail = params.tire.radius_mm * Math.tan(casterRad) - params.caster_offset_mm / Math.cos(casterRad);

  return (
    <div className="flex h-full flex-col">
      <div className="flex items-center justify-between border-b border-slate-800 px-4 py-3">
        <h2 className="text-sm font-semibold tracking-wide text-slate-200">SETUP</h2>
        <button
          onClick={onRestore}
          className="rounded border border-slate-700 px-2 py-1 text-[11px] text-slate-300 hover:bg-slate-800"
        >
          Restaurar padrão
        </button>
      </div>
      {error && <div className="border-b border-red-900/50 bg-red-950/40 px-4 py-2 text-xs text-red-300">{error}</div>}

      <div className="flex-1 overflow-y-auto px-4 pb-6">
        {GROUPS.map((g) => (
          <section key={g.title} className="mt-4">
            <h3 className="mb-2 text-[11px] font-semibold uppercase tracking-widest text-sky-400/80">{g.title}</h3>
            <div className="space-y-3">
              {g.fields.map((f) => {
                const scale = f.scale ?? 1;
                const shown = getPath(params, f.path) * scale;
                return (
                  <label key={f.path} className="block">
                    <div className="flex items-baseline justify-between text-xs">
                      <span className="text-slate-400">{f.label}</span>
                      <span className="tabular-nums text-slate-100">
                        {shown.toFixed(f.decimals ?? 0)} <span className="text-slate-500">{f.unit}</span>
                      </span>
                    </div>
                    <input
                      type="range"
                      min={f.min}
                      max={f.max}
                      step={f.step}
                      value={shown}
                      onChange={(e) => onChange(setPath(params, f.path, Number(e.target.value) / scale))}
                      className="mt-1 w-full accent-sky-500"
                    />
                  </label>
                );
              })}
            </div>
            {g.title === 'Direção' && (
              <p className="mt-2 text-[11px] leading-4 text-slate-400">
                Trail mecânico resultante: <span className="text-slate-200">{mechTrail.toFixed(1)} mm</span>{' '}
                (raio do pneu × tan caster − offset).
              </p>
            )}
            {g.title === 'Suspensão' && (
              <label className="mt-3 flex items-start gap-2 text-sm text-slate-300">
                <input
                  type="checkbox"
                  checked={params.traction_control}
                  onChange={(e) => onChange({ ...params, traction_control: e.target.checked })}
                  className="mt-0.5 accent-sky-500"
                />
                <span>
                  Controle de tração
                  <span className="block text-[11px] leading-4 text-slate-500">
                    Desligado, pedir velocidade em curva pode girar o carro (diferencial aberto).
                  </span>
                </span>
              </label>
            )}
          </section>
        ))}
      </div>
    </div>
  );
}
