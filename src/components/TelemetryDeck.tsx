import { palette } from '../lib/theme';
import { useEffect, useRef, useState } from 'react';
import uPlot from 'uplot';
import 'uplot/dist/uPlot.min.css';
import { store, WINDOW_S, type History } from '../lib/store';
import type { VehicleState } from '../types/telemetry';
import { TireChart } from './TireChart';

interface SeriesDef {
  label: string;
  color: string;
}

/**
 * `minSpan`: faixa mínima do eixo y. Sem ela, em regime constante o autoescala amplia um ruído
 * de 0,1% até ocupar o gráfico inteiro e parece uma oscilação de verdade.
 */
function LiveChart(props: { title: string; unit: string; series: SeriesDef[]; data: (h: History) => number[][]; minSpan: number }) {
  const { title, unit, series, data, minSpan } = props;
  const wrapRef = useRef<HTMLDivElement>(null);
  const dataRef = useRef(data);
  dataRef.current = data;

  useEffect(() => {
    const wrap = wrapRef.current!;
    const axis = {
      stroke: palette().axisText,
      grid: { stroke: palette().grid, width: 1 },
      ticks: { stroke: palette().grid, width: 1 },
      font: '10px ui-monospace, Menlo, Consolas, monospace',
    };
    const u = new uPlot(
      {
        width: Math.max(200, wrap.clientWidth),
        height: 100,
        legend: { show: false },
        cursor: { show: false },
        select: { show: false, left: 0, top: 0, width: 0, height: 0 },
        scales: {
          x: { time: false },
          y: {
            range: (_u, lo, hi) => {
              if (!Number.isFinite(lo) || !Number.isFinite(hi)) return [-minSpan / 2, minSpan / 2];
              const pad = Math.max(0, minSpan - (hi - lo)) / 2;
              const m = (hi - lo + 2 * pad) * 0.06;
              return [lo - pad - m, hi + pad + m];
            },
          },
        },
        axes: [
          { ...axis, size: 28, values: (_u, vals) => vals.map((v) => v.toFixed(0)) },
          { ...axis, size: 46 },
        ],
        series: [
          {},
          ...series.map((s) => ({ label: s.label, stroke: s.color, width: 1.5, points: { show: false } })),
        ],
      },
      [[], ...series.map(() => [])] as uPlot.AlignedData,
      wrap,
    );

    const ro = new ResizeObserver(() => u.setSize({ width: Math.max(200, wrap.clientWidth), height: 100 }));
    ro.observe(wrap);

    // ~30 fps é suficiente para um gráfico e poupa a GPU/CPU.
    const id = window.setInterval(() => {
      const d = dataRef.current(store.hist);
      if (d[0].length < 2) return;
      // Eixo x em "segundos atrás" (−10 … 0): a janela desliza e o tempo absoluto não interessa.
      const tEnd = d[0][d[0].length - 1];
      d[0] = d[0].map((t) => t - tEnd);
      u.setData(d as uPlot.AlignedData, false);
      u.setScale('x', { min: -WINDOW_S, max: 0 });
    }, 33);

    return () => {
      window.clearInterval(id);
      ro.disconnect();
      u.destroy();
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  return (
    <div className="px-4 pt-3">
      <div className="mb-1 flex items-center justify-between text-[11px]">
        <span className="font-semibold uppercase tracking-wider text-slate-400">
          {title} <span className="font-normal normal-case text-slate-600">[{unit}]</span>
        </span>
        <span className="flex gap-3">
          {series.map((s) => (
            <span key={s.label} className="flex items-center gap-1 text-slate-400">
              <i className="inline-block h-0.5 w-3" style={{ background: s.color }} />
              {s.label}
            </span>
          ))}
        </span>
      </div>
      <div ref={wrapRef} />
    </div>
  );
}

function Readout({ label, value, unit }: { label: string; value: string; unit: string }) {
  return (
    <div className="rounded border border-slate-800 bg-slate-900/50 px-2.5 py-1.5">
      <div className="text-[10px] uppercase tracking-wider text-slate-500">{label}</div>
      <div className="text-lg leading-6 tabular-nums text-slate-100">
        {value} <span className="text-xs text-slate-500">{unit}</span>
      </div>
    </div>
  );
}

export function TelemetryDeck() {
  const [s, setS] = useState<VehicleState | null>(null);
  useEffect(() => {
    const id = window.setInterval(() => setS(store.latest), 100); // 10 Hz para os números
    return () => window.clearInterval(id);
  }, []);

  return (
    <div className="flex h-full flex-col overflow-y-auto pb-4">
      <div className="border-b border-slate-800 px-4 py-3">
        <h2 className="text-sm font-semibold tracking-wide text-slate-200">TELEMETRIA</h2>
      </div>
      <div className="grid grid-cols-2 gap-2 px-4 pt-3">
        <Readout label="Velocidade" value={s ? s.speed_kmh.toFixed(1) : '–'} unit="km/h" />
        <Readout label="Acel. lateral" value={s ? s.ay_g.toFixed(2) : '–'} unit="g" />
        <Readout label="Torque volante" value={s ? s.steering_torque_nm.toFixed(1) : '–'} unit="N·m" />
        <Readout label="Deriva do corpo β" value={s ? s.body_slip_deg.toFixed(1) : '–'} unit="°" />
        <Readout label="Taxa de guinada" value={s ? s.yaw_rate_deg_s.toFixed(1) : '–'} unit="°/s" />
        <Readout label="Torque geom. (KPI+caster)" value={s ? s.steering_torque_vertical_nm.toFixed(2) : '–'} unit="N·m" />
        <Readout
          label="Downforce"
          value={s ? (s.downforce_n > 0 ? s.downforce_n.toFixed(0) : 'sem asa') : '–'}
          unit={s && s.downforce_n > 0 ? 'N' : ''}
        />
        <Readout
          label="Erro lateral (piloto)"
          value={s && s.driver_active ? s.cross_track_m.toFixed(2) : '–'}
          unit="m"
        />
      </div>

      <LiveChart
        title="Torque no volante"
        unit="N·m"
        series={[{ label: 'torque', color: palette().series.torque }]}
        data={(h) => [h.t, h.torque]}
        minSpan={4}
      />
      <LiveChart
        title="Aceleração lateral"
        unit="g"
        series={[{ label: 'ay', color: palette().series.ay }]}
        data={(h) => [h.t, h.ay]}
        minSpan={0.4}
      />
      <LiveChart
        title="Taxa de guinada"
        unit="°/s"
        series={[{ label: 'r', color: palette().series.r }]}
        data={(h) => [h.t, h.yawRate]}
        minSpan={20}
      />
      <LiveChart
        title="Deriva média por eixo"
        unit="°"
        series={[
          { label: 'dianteiro', color: palette().series.front },
          { label: 'traseiro', color: palette().series.rear },
        ]}
        data={(h) => [h.t, h.alphaF, h.alphaR]}
        minSpan={2}
      />
      <TireChart />
    </div>
  );
}
