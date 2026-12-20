import { useState } from 'react';
import { SetupPicker } from './SetupPicker';
import type { ManeuverParams, SetupFile, VehicleParams } from '../types/telemetry';

// Todos os parâmetros do setup ficam editáveis aqui. Cada campo tem slider (ajuste rápido) e caixa
// numérica (valor exato, como sai do CAD ou da balança). A caixa aceita valores fora da faixa do
// slider; quem decide se é fisicamente válido é o Rust (`VehicleParams::validate`), e o erro
// aparece no topo do painel.

interface NumField {
  /** Caminho no objeto: "ackermann_pct", "tire.mu_peak" ou "m.slalom_cones" (provas). */
  path: string;
  label: string;
  unit: string;
  min: number;
  max: number;
  step: number;
  /** Fator entre o valor guardado e o exibido (ex.: 0,48 → 48 %). */
  scale?: number;
  decimals?: number;
  hint?: string;
  /** Campo só aparece quando este booleano do setup está ligado. */
  showWhen?: string;
}
interface BoolField {
  path: string;
  label: string;
  bool: true;
  hint?: string;
}
type Field = NumField | BoolField;

interface Group {
  title: string;
  fields: Field[];
  /** main: sempre visível; advanced: dentro de "Avançado"; sim: dentro de "Ajustes do simulador". */
  section: 'main' | 'advanced' | 'sim';
  note?: string;
}

const GROUPS: Group[] = [
  {
    title: 'Direção',
    section: 'main',
    fields: [
      { path: 'steering_lock_deg', label: 'Curso do volante (cada lado)', unit: '°', min: 60, max: 270, step: 5 },
      { path: 'steering_ratio', label: 'Steering ratio', unit: ':1', min: 3, max: 9, step: 0.1, decimals: 1 },
      { path: 'ackermann_pct', label: 'Ackermann', unit: '%', min: -50, max: 150, step: 5 },
      { path: 'caster_deg', label: 'Caster', unit: '°', min: 0, max: 10, step: 0.5, decimals: 1 },
      { path: 'caster_offset_mm', label: 'Offset do cubo (caster offset)', unit: 'mm', min: -10, max: 40, step: 1 },
      { path: 'scrub_radius_mm', label: 'Scrub radius', unit: 'mm', min: -20, max: 60, step: 1 },
      { path: 'kpi_deg', label: 'KPI (inclinação do pino mestre)', unit: '°', min: 0, max: 15, step: 0.5, decimals: 1 },
      {
        path: 'rack_friction_nm',
        label: 'Atrito da cremalheira (no volante)',
        unit: 'N·m',
        min: 0,
        max: 5,
        step: 0.1,
        decimals: 1,
        hint: 'Medido no carro com as rodas no ar; 0 até ter o valor.',
      },
    ],
  },
  {
    title: 'Suspensão',
    section: 'main',
    fields: [
      {
        path: 'tlltd_front',
        label: 'TLLTD dianteiro',
        unit: '%',
        min: 30,
        max: 70,
        step: 1,
        scale: 100,
        hint: 'Fração da transferência de carga lateral no eixo dianteiro (molas, barras, centros de rolagem).',
      },
    ],
  },
  {
    title: 'Massa e geometria',
    section: 'main',
    fields: [
      { path: 'mass_kg', label: 'Massa com piloto', unit: 'kg', min: 180, max: 400, step: 1 },
      { path: 'front_weight_dist', label: 'Peso na frente', unit: '%', min: 40, max: 60, step: 0.5, scale: 100, decimals: 1 },
      { path: 'cg_height_mm', label: 'Altura do CG', unit: 'mm', min: 180, max: 400, step: 5 },
      {
        path: 'wheelbase_mm',
        label: 'Entre-eixos',
        unit: 'mm',
        min: 1500,
        max: 1800,
        step: 5,
        hint: 'Regulamento FSAE: mínimo 1525 mm.',
      },
      { path: 'track_front_mm', label: 'Bitola dianteira', unit: 'mm', min: 1050, max: 1350, step: 5 },
      { path: 'track_rear_mm', label: 'Bitola traseira', unit: 'mm', min: 1000, max: 1350, step: 5 },
      { path: 'yaw_inertia_kgm2', label: 'Inércia em guinada Iz', unit: 'kg·m²', min: 60, max: 200, step: 1 },
    ],
  },
  {
    title: 'Aerodinâmica',
    section: 'main',
    note: 'Opcional: ligue quando o carro tiver asa.',
    fields: [
      { path: 'aero_enabled', label: 'Carro com asa', bool: true },
      {
        path: 'aero_cla_m2',
        label: 'CL·A (downforce)',
        unit: 'm²',
        min: 0,
        max: 6,
        step: 0.1,
        decimals: 2,
        showWhen: 'aero_enabled',
      },
      {
        path: 'aero_cop_front',
        label: 'Centro de pressão (dianteiro)',
        unit: '%',
        min: 20,
        max: 80,
        step: 1,
        scale: 100,
        showWhen: 'aero_enabled',
      },
      {
        path: 'aero_cda_m2',
        label: 'CdA com asa',
        unit: 'm²',
        min: 0.5,
        max: 3,
        step: 0.05,
        decimals: 2,
        showWhen: 'aero_enabled',
      },
    ],
  },
  {
    title: 'Pneu (Magic Formula)',
    section: 'advanced',
    note: 'Ordens de grandeza para um Hoosier 18×7,5-10. Substitua pelos coeficientes ajustados com o TTC.',
    fields: [
      { path: 'tire.mu_peak', label: 'μ de pico (em Fz0)', unit: '', min: 0.8, max: 2.8, step: 0.01, decimals: 2 },
      { path: 'tire.fz0_n', label: 'Carga nominal Fz0', unit: 'N', min: 300, max: 1500, step: 10 },
      {
        path: 'tire.mu_load_slope',
        label: 'dμ/dFz (sensibilidade à carga)',
        unit: '×10⁻⁴/N',
        min: -6,
        max: 0,
        step: 0.1,
        scale: 1e4,
        decimals: 1,
      },
      { path: 'tire.cs_c1', label: 'Rigidez de curvatura c1', unit: '', min: 10, max: 80, step: 0.5, decimals: 1 },
      { path: 'tire.cs_c2', label: 'Rigidez de curvatura c2', unit: '', min: 0.5, max: 5, step: 0.05, decimals: 2 },
      { path: 'tire.shape_c', label: 'Fator de forma C', unit: '', min: 1.05, max: 2.5, step: 0.01, decimals: 2 },
      { path: 'tire.curvature_e', label: 'Fator de curvatura E', unit: '', min: -5, max: 1, step: 0.05, decimals: 2 },
      { path: 'tire.pneumatic_trail0_mm', label: 'Trail pneumático em α = 0', unit: 'mm', min: 0, max: 60, step: 1 },
      { path: 'tire.trail_zero_alpha_deg', label: 'α em que o trail zera', unit: '°', min: 3, max: 20, step: 0.5, decimals: 1 },
      { path: 'tire.radius_mm', label: 'Raio carregado do pneu', unit: 'mm', min: 180, max: 300, step: 0.5, decimals: 1 },
    ],
  },
  {
    title: 'Trem de força e resistências',
    section: 'advanced',
    note: 'Tração traseira, diferencial aberto (fixos no modelo atual).',
    fields: [
      { path: 'power_kw', label: 'Potência nas rodas', unit: 'kW', min: 5, max: 120, step: 1 },
      { path: 'brake_bias_front', label: 'Balanço de freio (dianteiro)', unit: '%', min: 40, max: 80, step: 1, scale: 100 },
      { path: 'drag_cda_m2', label: 'Área × coef. de arrasto (CdA)', unit: 'm²', min: 0.3, max: 2.5, step: 0.05, decimals: 2 },
      {
        path: 'air_density',
        label: 'Densidade do ar',
        unit: 'kg/m³',
        min: 0.9,
        max: 1.3,
        step: 0.01,
        decimals: 2,
      },
      { path: 'rolling_resistance', label: 'Resistência ao rolamento', unit: '', min: 0, max: 0.05, step: 0.001, decimals: 3 },
    ],
  },
  {
    title: 'Ajustes do simulador',
    section: 'sim',
    note: 'Não são números do carro: controlam o piloto virtual e o modelo numérico.',
    fields: [
      {
        path: 'traction_control',
        label: 'Controle de tração',
        bool: true,
        hint: 'Desligado por padrão. Ligado, corta tração para o carro não rodar ao acelerar em curva.',
      },
      { path: 'tc_margin', label: 'Margem do controle de tração', unit: '%', min: 50, max: 100, step: 1, scale: 100 },
      { path: 'speed_kp', label: 'Ganho do controle de velocidade', unit: '1/s', min: 0.2, max: 8, step: 0.1, decimals: 1 },
      { path: 'steer_rate_limit_deg_s', label: 'Velocidade máx. do volante', unit: '°/s', min: 100, max: 2000, step: 50 },
      {
        path: 'load_transfer_tau_s',
        label: 'Atraso da transferência de carga',
        unit: 'ms',
        min: 5,
        max: 150,
        step: 1,
        scale: 1000,
      },
    ],
  },
  {
    title: 'Provas',
    section: 'advanced',
    fields: [
      {
        path: 'm.skidpad_radius_m',
        label: 'Raio da trajetória do Skidpad',
        unit: 'm',
        min: 5,
        max: 20,
        step: 0.025,
        decimals: 3,
      },
      { path: 'm.skidpad_width_m', label: 'Largura da pista do Skidpad', unit: 'm', min: 1.5, max: 6, step: 0.25, decimals: 2 },
      { path: 'm.slalom_spacing_m', label: 'Espaçamento do slalom', unit: 'm', min: 5, max: 20, step: 0.5, decimals: 1 },
      { path: 'm.slalom_amp_m', label: 'Desvio lateral do slalom', unit: 'm', min: 0.5, max: 3, step: 0.1, decimals: 1 },
      { path: 'm.slalom_cones', label: 'Número de cones', unit: '', min: 3, max: 20, step: 1 },
    ],
  },
];

type Root = { v: VehicleParams; m: ManeuverParams };

function getPath(r: Root, path: string): unknown {
  const [obj, keys] = path.startsWith('m.') ? [r.m, path.slice(2).split('.')] : [r.v, path.split('.')];
  return keys.reduce<unknown>((o, k) => (o as Record<string, unknown>)[k], obj);
}

function setPath<T extends object>(obj: T, path: string, value: unknown): T {
  const next = structuredClone(obj);
  const keys = path.split('.');
  let o = next as unknown as Record<string, unknown>;
  for (const k of keys.slice(0, -1)) o = o[k] as Record<string, unknown>;
  o[keys[keys.length - 1]] = value;
  return next;
}

/** Caixa numérica que só confirma em Enter ou ao sair do campo (não briga com a digitação). */
function NumberBox({ value, decimals, onCommit }: { value: number; decimals: number; onCommit: (v: number) => void }) {
  const [draft, setDraft] = useState<string | null>(null);
  const shown = draft ?? value.toFixed(decimals);
  const commit = () => {
    if (draft === null) return;
    const v = Number(draft.replace(',', '.'));
    if (Number.isFinite(v)) onCommit(v);
    setDraft(null);
  };
  return (
    <input
      type="text"
      inputMode="decimal"
      value={shown}
      onChange={(e) => setDraft(e.target.value)}
      onBlur={commit}
      onKeyDown={(e) => {
        if (e.key === 'Enter') (e.target as HTMLInputElement).blur();
        if (e.key === 'Escape') setDraft(null);
      }}
      className="w-[72px] rounded border border-slate-700 bg-slate-900 px-1.5 py-0.5 text-right text-xs tabular-nums text-slate-100 focus:border-sky-500 focus:outline-none"
    />
  );
}

interface Props {
  params: VehicleParams | null;
  maneuver: ManeuverParams;
  onChange: (next: VehicleParams) => void;
  onManeuver: (next: ManeuverParams) => void;
  onRestore: () => void;
  onSave: (name: string) => void;
  onLoad: (file: SetupFile) => void;
  error: string | null;
  fileMsg: string | null;
}

export function SetupPanel(p: Props) {
  const [saving, setSaving] = useState(false);
  const [name, setName] = useState('');
  const [loadErr, setLoadErr] = useState<string | null>(null);

  const params = p.params;
  if (!params) {
    return <div className="p-4 text-sm text-slate-500">Carregando setup…</div>;
  }
  const root: Root = { v: params, m: p.maneuver };
  const set = (path: string, value: unknown) => {
    if (path.startsWith('m.')) p.onManeuver(setPath(p.maneuver, path.slice(2), value));
    else p.onChange(setPath(params, path, value));
  };

  // Mesmo cálculo de VehicleParams::trail_mech() no Rust: t = R·tan(caster) − offset/cos(caster).
  const casterRad = (params.caster_deg * Math.PI) / 180;
  const mechTrail = params.tire.radius_mm * Math.tan(casterRad) - params.caster_offset_mm / Math.cos(casterRad);

  const smallBtn = 'rounded border border-slate-700 px-2 py-1 text-[11px] text-slate-300 hover:bg-slate-800';

  const renderField = (f: Field) => {
    if ('bool' in f) {
      return (
        <label key={f.path} className="flex items-start gap-2 text-xs text-slate-300">
          <input
            type="checkbox"
            checked={Boolean(getPath(root, f.path))}
            onChange={(e) => set(f.path, e.target.checked)}
            className="mt-0.5 accent-sky-500"
          />
          <span>
            {f.label}
            {f.hint && <span className="block text-[11px] leading-4 text-slate-500">{f.hint}</span>}
          </span>
        </label>
      );
    }
    if (f.showWhen && !getPath(root, f.showWhen)) return null;
    const scale = f.scale ?? 1;
    const decimals = f.decimals ?? 0;
    const shown = (getPath(root, f.path) as number) * scale;
    const integer = f.path === 'm.slalom_cones';
    const commit = (v: number) => set(f.path, integer ? Math.round(v) : v / scale);
    return (
      <div key={f.path}>
        <div className="flex items-center justify-between gap-2 text-xs">
          <span className="text-slate-400">{f.label}</span>
          <span className="flex shrink-0 items-center gap-1">
            <NumberBox value={shown} decimals={decimals} onCommit={commit} />
            <span className="w-9 text-[11px] text-slate-500">{f.unit}</span>
          </span>
        </div>
        <input
          type="range"
          min={f.min}
          max={f.max}
          step={f.step}
          value={Math.min(f.max, Math.max(f.min, shown))}
          onChange={(e) => commit(Number(e.target.value))}
          className="mt-1 w-full accent-sky-500"
        />
        {f.hint && <p className="text-[11px] leading-4 text-slate-500">{f.hint}</p>}
      </div>
    );
  };

  const heading = 'text-[11px] font-semibold uppercase tracking-widest text-sky-400/80';
  const renderGroup = (g: Group) => (
    <section key={g.title} className="mt-4">
      <h3 className={`mb-2 ${heading}`}>{g.title}</h3>
      {g.note && <p className="mb-2 text-[11px] leading-4 text-slate-500">{g.note}</p>}
      <div className="space-y-3">{g.fields.map(renderField)}</div>
      {g.title === 'Direção' && (
        <p className="mt-2 text-[11px] leading-4 text-slate-400">
          Trail mecânico resultante: <span className="text-slate-200">{mechTrail.toFixed(1)} mm</span> (raio do pneu × tan caster
          − offset).
        </p>
      )}
    </section>
  );
  const collapsible = (title: string, hint: string, groups: Group[]) => (
    <details className="group mt-5 border-t border-slate-800 pt-3">
      <summary className="cursor-pointer select-none list-none text-xs font-semibold text-slate-300">
        <span className="mr-1.5 inline-block transition-transform group-open:rotate-90">›</span>
        {title}
        <span className="ml-1.5 font-normal text-slate-500">{hint}</span>
      </summary>
      {groups.map(renderGroup)}
    </details>
  );

  return (
    <div className="flex h-full flex-col">
      <div className="border-b border-slate-800 px-4 py-3">
        <div className="flex items-center justify-between">
          <h2 className="text-sm font-semibold tracking-wide text-slate-200">SETUP</h2>
          <div className="flex gap-1.5">
            <button className={smallBtn} onClick={() => setSaving((s) => !s)}>
              Salvar
            </button>
            <SetupPicker
              label="Carregar"
              className={smallBtn}
              align="left"
              onPick={(s) => {
                setLoadErr(null);
                p.onLoad(s);
              }}
              onError={setLoadErr}
            />
            <button className={smallBtn} onClick={p.onRestore} title="Volta todos os valores ao padrão">
              Padrão
            </button>
          </div>
        </div>
        {saving && (
          <form
            className="mt-2 flex gap-1.5"
            onSubmit={(e) => {
              e.preventDefault();
              p.onSave(name.trim() || 'setup');
              setSaving(false);
            }}
          >
            <input
              autoFocus
              value={name}
              onChange={(e) => setName(e.target.value)}
              placeholder="ex.: E25-ackermann-60"
              className="min-w-0 flex-1 rounded border border-slate-700 bg-slate-900 px-2 py-1 text-xs text-slate-100 focus:border-sky-500 focus:outline-none"
            />
            <button type="submit" className="rounded bg-sky-600 px-2 py-1 text-[11px] text-white hover:bg-sky-500">
              Salvar arquivo
            </button>
          </form>
        )}
        <p className="mt-2 text-[11px] leading-4 text-slate-500">O setup fica salvo ao fechar o app.</p>
        {p.fileMsg && <p className="mt-1 break-all text-[11px] text-emerald-400">{p.fileMsg}</p>}
        {loadErr && <p className="mt-1 text-[11px] text-red-300">{loadErr}</p>}
      </div>
      {p.error && <div className="border-b border-red-900/50 bg-red-950/40 px-4 py-2 text-xs text-red-300">{p.error}</div>}

      <div className="flex-1 overflow-y-auto px-4 pb-6">
        {GROUPS.filter((g) => g.section === 'main').map(renderGroup)}
        {collapsible(
          'Avançado',
          'pneu, trem de força, provas',
          GROUPS.filter((g) => g.section === 'advanced'),
        )}
        {collapsible(
          'Ajustes do simulador',
          'não são do carro',
          GROUPS.filter((g) => g.section === 'sim'),
        )}
      </div>
    </div>
  );
}
