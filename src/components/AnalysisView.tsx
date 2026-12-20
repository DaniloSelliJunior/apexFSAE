// Etapa 5: roda a bateria padronizada (rampa ISO 4138 + degraus ISO 7401) e compara o setup
// atual (B) com um setup de referência (A), fixado da tela ou carregado de arquivo.
import { useMemo, useState } from 'react';
import type { AnalysisConfig, AnalysisReport, ManeuverParams, VehicleParams } from '../types/telemetry';
import { api } from '../lib/api';
import { palette } from '../lib/theme';
import { SetupPicker } from './SetupPicker';
import { XYChart, type Series } from './XYChart';

interface Ref {
  name: string;
  params: VehicleParams;
  maneuver: ManeuverParams;
}

interface Props {
  params: VehicleParams | null;
  maneuver: ManeuverParams;
}

type Row = {
  label: string;
  unit: string;
  get: (r: AnalysisReport) => number;
  decimals: number;
  /** Como ler a diferença (texto curto exibido como dica). */
  hint?: string;
  /** Aparece na tabela resumida. */
  main?: boolean;
};

function rows(speeds: number[]): Row[] {
  const base: Row[] = [
    {
      label: 'Gradiente de subesterço (roda)',
      unit: '°/g',
      get: (r) => r.ramp.understeer_gradient_deg_g,
      decimals: 3,
      hint: '> 0 subesterço, < 0 sobresterço',
      main: true,
    },
    { label: 'Gradiente de subesterço (volante)', unit: '°/g', get: (r) => r.ramp.understeer_gradient_sw_deg_g, decimals: 2 },
    {
      label: 'Gradiente de torque no volante',
      unit: 'N·m/g',
      get: (r) => r.ramp.torque_gradient_nm_g,
      decimals: 2,
      hint: 'peso da direção no trecho linear',
      main: true,
    },
    { label: 'Gradiente de deriva do corpo β', unit: '°/g', get: (r) => r.ramp.body_slip_gradient_deg_g, decimals: 2 },
    { label: 'Aceleração lateral máxima', unit: 'g', get: (r) => r.ramp.ay_max_g, decimals: 3, main: true },
    { label: 'Volante no ay máximo', unit: '°', get: (r) => r.ramp.sw_at_ay_max_deg, decimals: 1 },
    { label: 'Pico de torque no volante', unit: 'N·m', get: (r) => r.ramp.torque_peak_nm, decimals: 2, main: true },
    {
      label: 'ay no pico de torque',
      unit: 'g',
      get: (r) => r.ramp.ay_at_torque_peak_g,
      decimals: 3,
      hint: 'depois daqui o volante alivia',
    },
    {
      label: 'Volta no Skidpad (estimada)',
      unit: 's',
      get: (r) => r.ramp.skidpad_time_est_s,
      decimals: 3,
      hint: 'regime permanente no ay máximo',
      main: true,
    },
    {
      label: 'Rampa alta: gradiente de subesterço',
      unit: '°/g',
      get: (r) => r.ramp_high.understeer_gradient_deg_g,
      decimals: 3,
      hint: 'muda com a velocidade se houver asa',
    },
    { label: 'Rampa alta: aceleração lateral máxima', unit: 'g', get: (r) => r.ramp_high.ay_max_g, decimals: 3 },
    {
      label: 'Baixa velocidade: torque no batente',
      unit: 'N·m',
      get: (r) => r.sweep.torque_at_lock_nm,
      decimals: 2,
      hint: 'grampo',
      main: true,
    },
    {
      label: 'Baixa velocidade: parcela KPI + caster no batente',
      unit: 'N·m',
      get: (r) => r.sweep.vertical_at_lock_nm,
      decimals: 2,
    },
    {
      label: 'Baixa velocidade: histerese a meio curso',
      unit: 'N·m',
      get: (r) => r.sweep.torque_half_out_nm - r.sweep.torque_half_back_nm,
      decimals: 2,
      hint: 'ida − volta = dinâmica do carro + 2× atrito',
    },
  ];
  speeds.forEach((v, i) => {
    base.push(
      {
        label: `Degrau ${v} km/h: tempo de resposta`,
        unit: 'ms',
        get: (r) => (r.steps[i]?.response_time_s ?? NaN) * 1000,
        decimals: 0,
      },
      { label: `Degrau ${v} km/h: tempo de pico`, unit: 'ms', get: (r) => (r.steps[i]?.peak_time_s ?? NaN) * 1000, decimals: 0 },
      { label: `Degrau ${v} km/h: sobressinal`, unit: '%', get: (r) => r.steps[i]?.overshoot_pct ?? NaN, decimals: 1 },
      { label: `Degrau ${v} km/h: ganho de guinada`, unit: '(°/s)/°', get: (r) => r.steps[i]?.yaw_gain ?? NaN, decimals: 3 },
    );
  });
  return base;
}

const field =
  'w-16 rounded border border-slate-700 bg-slate-900 px-1.5 py-0.5 text-right text-xs tabular-nums text-slate-100 focus:border-sky-500 focus:outline-none';
const btn =
  'rounded border border-slate-700 bg-slate-800/70 px-3 py-1.5 text-xs text-slate-200 hover:bg-slate-700 disabled:opacity-40';

export function AnalysisView({ params, maneuver }: Props) {
  const { a: COLOR_A, b: COLOR_B, steps: STEP_COLORS } = palette();
  const [cfg, setCfg] = useState<AnalysisConfig>({
    ramp_speed_kmh: 40,
    ramp_rate_deg_s: 4,
    step_speeds_kmh: [30, 50, 70],
    step_ay_g: 0.4,
    ramp_speed_high_kmh: 70,
    sweep_speed_kmh: 10,
    sweep_rate_deg_s: 30,
  });
  const [speedsText, setSpeedsText] = useState('30, 50, 70');
  const [ref, setRef] = useState<Ref | null>(null);
  const [repA, setRepA] = useState<AnalysisReport | null>(null);
  const [repB, setRepB] = useState<AnalysisReport | null>(null);
  const [busy, setBusy] = useState(false);
  const [err, setErr] = useState<string | null>(null);
  const [ranCfg, setRanCfg] = useState<AnalysisConfig | null>(null);
  const [showAll, setShowAll] = useState(false);

  const run = async () => {
    if (!params) return;
    const speeds = speedsText
      .split(/[;,\s]+/)
      .map((s) => Number(s.replace(',', '.')))
      .filter((v) => Number.isFinite(v) && v > 0);
    const c = { ...cfg, step_speeds_kmh: speeds };
    setBusy(true);
    setErr(null);
    try {
      const [b, a] = await Promise.all([
        api.runAnalysis(params, maneuver, c),
        ref ? api.runAnalysis(ref.params, ref.maneuver, c) : Promise.resolve(null),
      ]);
      setRepB(b);
      setRepA(a);
      setRanCfg(c);
    } catch (e) {
      setErr(String(e));
    } finally {
      setBusy(false);
    }
  };

  const fixCurrent = () => {
    if (!params) return;
    setRef({
      name: 'setup fixado às ' + new Date().toLocaleTimeString('pt-BR'),
      params: structuredClone(params),
      maneuver: structuredClone(maneuver),
    });
    setRepA(null);
  };

  const tableRows = useMemo(() => rows(ranCfg?.step_speeds_kmh ?? []), [ranCfg]);

  const handling: Series[] = [];
  const handlingHigh: Series[] = [];
  const torque: Series[] = [];
  const steps: Series[] = [];
  const sweep: Series[] = [];
  const addRamp = (r: AnalysisReport | null, label: string, color: string, dashed: boolean) => {
    if (!r) return;
    handling.push({ label, color, dashed, points: r.ramp.points.map((p) => [p.ay_g, p.steering_wheel_deg]) });
    handlingHigh.push({ label, color, dashed, points: r.ramp_high.points.map((p) => [p.ay_g, p.steering_wheel_deg]) });
    torque.push({ label, color, dashed, points: r.ramp.points.map((p) => [p.ay_g, p.steering_torque_nm]) });
    // ida e volta num traço só: o laço mostra a histerese
    sweep.push({ label, color, dashed, points: [...r.sweep.out, ...r.sweep.back] });
    r.steps.forEach((s, i) =>
      steps.push({ label: `${label} ${s.speed_kmh} km/h`, color: STEP_COLORS[i % STEP_COLORS.length], dashed, points: s.trace }),
    );
  };
  addRamp(repA, 'A', COLOR_A, true);
  addRamp(repB, 'B', COLOR_B, false);

  return (
    <div className="h-full overflow-y-auto bg-[var(--bg)] p-4 text-xs text-slate-300">
      <div className="mb-3 flex flex-wrap items-end gap-x-5 gap-y-3">
        <label className="flex flex-col gap-1">
          <span className="text-slate-500">Rampa (velocidade)</span>
          <span className="flex items-center gap-1">
            <input
              className={field}
              value={cfg.ramp_speed_kmh}
              onChange={(e) => setCfg({ ...cfg, ramp_speed_kmh: Number(e.target.value) || 0 })}
            />{' '}
            km/h
          </span>
        </label>
        <label className="flex flex-col gap-1">
          <span className="text-slate-500">Rampa alta</span>
          <span className="flex items-center gap-1">
            <input
              className={field}
              value={cfg.ramp_speed_high_kmh}
              onChange={(e) => setCfg({ ...cfg, ramp_speed_high_kmh: Number(e.target.value) || 0 })}
            />{' '}
            km/h
          </span>
        </label>
        <label className="flex flex-col gap-1">
          <span className="text-slate-500">Rampa (taxa do volante)</span>
          <span className="flex items-center gap-1">
            <input
              className={field}
              value={cfg.ramp_rate_deg_s}
              onChange={(e) => setCfg({ ...cfg, ramp_rate_deg_s: Number(e.target.value) || 0 })}
            />{' '}
            °/s
          </span>
        </label>
        <label className="flex flex-col gap-1">
          <span className="text-slate-500">Degraus (velocidades)</span>
          <span className="flex items-center gap-1">
            <input className={`${field} w-28`} value={speedsText} onChange={(e) => setSpeedsText(e.target.value)} /> km/h
          </span>
        </label>
        <label className="flex flex-col gap-1">
          <span className="text-slate-500">ay do degrau</span>
          <span className="flex items-center gap-1">
            <input
              className={field}
              value={cfg.step_ay_g}
              onChange={(e) => setCfg({ ...cfg, step_ay_g: Number(e.target.value) || 0 })}
            />{' '}
            g
          </span>
        </label>
        <label className="flex flex-col gap-1">
          <span className="text-slate-500">Varredura (baixa vel.)</span>
          <span className="flex items-center gap-1">
            <input
              className={field}
              value={cfg.sweep_speed_kmh}
              onChange={(e) => setCfg({ ...cfg, sweep_speed_kmh: Number(e.target.value) || 0 })}
            />{' '}
            km/h
          </span>
        </label>
        <button
          onClick={run}
          disabled={busy || !params}
          className="rounded bg-sky-600 px-4 py-1.5 text-xs font-medium text-white hover:bg-sky-500 disabled:opacity-50"
        >
          {busy ? 'Rodando…' : 'Rodar análise'}
        </button>
      </div>

      <div className="mb-4 flex flex-wrap items-center gap-2 rounded border border-slate-800 bg-[var(--surface)] px-3 py-2">
        <span className="font-semibold" style={{ color: COLOR_A }}>
          A (referência):
        </span>
        <span className="text-slate-400">{ref ? ref.name : 'nenhuma — a análise mostra só o setup atual'}</span>
        <span className="ml-auto flex gap-2">
          <button className={btn} onClick={fixCurrent} disabled={!params}>
            Fixar setup atual como A
          </button>
          <SetupPicker
            label="Setup salvo como A"
            className={btn}
            align="right"
            onPick={(s, file) => {
              setRef({ name: `${s.name} (${file})`, params: s.vehicle, maneuver: s.maneuver ?? maneuver });
              setRepA(null);
            }}
            onError={setErr}
          />
          {ref && (
            <button className={btn} onClick={() => (setRef(null), setRepA(null))}>
              Limpar A
            </button>
          )}
        </span>
        <span className="w-full text-slate-500">
          <span className="font-semibold" style={{ color: COLOR_B }}>
            B (atual):
          </span>{' '}
          o setup do painel da esquerda. Mude-o e rode de novo para comparar com A.
        </span>
      </div>

      {err && <div className="mb-3 rounded border border-red-900/50 bg-red-950/40 px-3 py-2 text-red-300">{err}</div>}

      {repB && (
        <table className="mb-4 w-full border-collapse text-xs">
          <thead>
            <tr className="border-b border-slate-800 text-left text-[11px] uppercase tracking-wider text-slate-500">
              <th className="py-1.5 font-medium">Métrica</th>
              {repA && (
                <th className="py-1.5 text-right font-medium" style={{ color: COLOR_A }}>
                  A
                </th>
              )}
              <th className="py-1.5 text-right font-medium" style={{ color: COLOR_B }}>
                B
              </th>
              {repA && <th className="py-1.5 text-right font-medium">B − A</th>}
              <th className="py-1.5 pl-3 font-medium">Unid.</th>
            </tr>
          </thead>
          <tbody>
            {tableRows
              .filter((r) => showAll || r.main)
              .map((r) => {
                const b = r.get(repB);
                const a = repA ? r.get(repA) : NaN;
                const raw = b - a;
                const d = Number(raw.toFixed(r.decimals)) === 0 ? 0 : raw; // evita "−0,0"
                const f = (v: number) => (Number.isFinite(v) ? v.toFixed(r.decimals) : '–');
                return (
                  <tr key={r.label} className="border-b border-slate-800/60">
                    <td className="py-1.5 text-slate-300" title={r.hint}>
                      {r.label}
                      {r.hint && <span className="ml-1.5 text-[10px] text-slate-600">{r.hint}</span>}
                    </td>
                    {repA && <td className="py-1.5 text-right tabular-nums text-slate-300">{f(a)}</td>}
                    <td className="py-1.5 text-right tabular-nums text-slate-100">{f(b)}</td>
                    {repA && (
                      <td
                        className={`py-1.5 text-right tabular-nums ${Math.abs(d) < 10 ** -r.decimals ? 'text-slate-500' : 'text-slate-200'}`}
                      >
                        {Number.isFinite(d) ? (d === 0 ? '0' : (d > 0 ? '+' : '') + d.toFixed(r.decimals)) : '–'}
                      </td>
                    )}
                    <td className="py-1.5 pl-3 text-slate-500">{r.unit}</td>
                  </tr>
                );
              })}
          </tbody>
        </table>
      )}
      {repB && (
        <button onClick={() => setShowAll((v) => !v)} className="-mt-2 mb-4 text-[11px] text-sky-400 hover:underline">
          {showAll ? 'Mostrar só as principais' : `Ver todas as métricas (${tableRows.length})`}
        </button>
      )}

      <div className="grid grid-cols-1 gap-3 xl:grid-cols-2">
        <XYChart
          title={`Curva de dirigibilidade (rampa a ${ranCfg?.ramp_speed_kmh ?? cfg.ramp_speed_kmh} km/h)`}
          xLabel="aceleração lateral [g]"
          yLabel="volante [°]"
          series={handling}
        />
        <XYChart title="Torque no volante" xLabel="aceleração lateral [g]" yLabel="torque [N·m]" series={torque} />
        <XYChart
          title={`Baixa velocidade (${ranCfg?.sweep_speed_kmh ?? cfg.sweep_speed_kmh} km/h): centro → batente → centro`}
          xLabel="volante [°]"
          yLabel="torque [N·m]"
          series={sweep}
        />
        <XYChart
          title={`Curva de dirigibilidade em alta (${ranCfg?.ramp_speed_high_kmh ?? cfg.ramp_speed_high_kmh} km/h)`}
          xLabel="aceleração lateral [g]"
          yLabel="volante [°]"
          series={handlingHigh}
        />
        <div className="xl:col-span-2">
          <XYChart
            title="Degrau de esterço: guinada normalizada (A tracejado)"
            xLabel="tempo desde o comando [s]"
            yLabel="r / r_regime"
            series={steps}
            yInclude={[0, 1]}
            height={240}
          />
        </div>
      </div>

      <p className="mt-3 text-[11px] leading-4 text-slate-500">
        Métricas medidas no simulador com manobras padronizadas (ISO 4138 e ISO 7401). Servem para comparar setups entre si: o
        pneu ainda não está calibrado com dados do TTC e o modelo não tem câmber nem relaxação do pneu, então os valores absolutos
        não são previsão do carro real. O torque em baixa velocidade não inclui a torção do pneu parado.
      </p>
    </div>
  );
}
