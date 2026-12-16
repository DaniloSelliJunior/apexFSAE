// Gráfico XY simples em canvas (séries com x próprios, o que o uPlot não faz bem).
import { useEffect, useRef } from 'react';
import { palette } from '../lib/theme';

export interface Series {
  label: string;
  color: string;
  points: [number, number][];
  dashed?: boolean;
}

interface Props {
  title: string;
  xLabel: string;
  yLabel: string;
  series: Series[];
  height?: number;
  /** Força o eixo y a incluir estes valores (ex.: 0 e 1 na resposta normalizada). */
  yInclude?: number[];
}

const M = { l: 48, r: 12, t: 10, b: 34 };

function niceStep(span: number, target = 5) {
  const raw = span / target;
  const mag = 10 ** Math.floor(Math.log10(raw));
  const n = raw / mag;
  return (n < 1.5 ? 1 : n < 3 ? 2 : n < 7 ? 5 : 10) * mag;
}

function fmt(v: number, step: number) {
  const d = Math.max(0, -Math.floor(Math.log10(step) + 1e-9));
  return v.toFixed(Math.min(d, 3));
}

export function XYChart({ title, xLabel, yLabel, series, height = 220, yInclude = [] }: Props) {
  const wrap = useRef<HTMLDivElement>(null);
  const cv = useRef<HTMLCanvasElement>(null);

  useEffect(() => {
    const draw = () => {
      const el = wrap.current;
      const canvas = cv.current;
      if (!el || !canvas) return;
      const ctx = canvas.getContext('2d')!;
      const dpr = window.devicePixelRatio || 1;
      const w = Math.max(200, el.clientWidth);
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(height * dpr);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, height);

      const all = series.flatMap((s) => s.points).filter((p) => Number.isFinite(p[0]) && Number.isFinite(p[1]));
      if (all.length === 0) {
        ctx.fillStyle = palette().faint;
        ctx.font = '12px ui-sans-serif, system-ui';
        ctx.textAlign = 'center';
        ctx.fillText('Rode a análise para ver as curvas', w / 2, height / 2);
        return;
      }
      let [x0, x1] = [Math.min(...all.map((p) => p[0])), Math.max(...all.map((p) => p[0]))];
      let [y0, y1] = [Math.min(...all.map((p) => p[1]), ...yInclude), Math.max(...all.map((p) => p[1]), ...yInclude)];
      if (x1 - x0 < 1e-9) x1 = x0 + 1;
      if (y1 - y0 < 1e-9) y1 = y0 + 1;
      const yPad = (y1 - y0) * 0.08;
      y0 -= yPad;
      y1 += yPad;
      const pw = w - M.l - M.r;
      const ph = height - M.t - M.b;
      const X = (x: number) => M.l + ((x - x0) / (x1 - x0)) * pw;
      const Y = (y: number) => M.t + (1 - (y - y0) / (y1 - y0)) * ph;

      ctx.font = '10px ui-monospace, Menlo, Consolas, monospace';
      ctx.lineWidth = 1;
      const xs = niceStep(x1 - x0);
      ctx.textAlign = 'center';
      for (let x = Math.ceil(x0 / xs) * xs; x <= x1 + 1e-9; x += xs) {
        ctx.strokeStyle = palette().grid;
        ctx.beginPath();
        ctx.moveTo(X(x), M.t);
        ctx.lineTo(X(x), M.t + ph);
        ctx.stroke();
        ctx.fillStyle = palette().axisText;
        ctx.fillText(fmt(x, xs), X(x), M.t + ph + 13);
      }
      const ys = niceStep(y1 - y0);
      ctx.textAlign = 'right';
      for (let y = Math.ceil(y0 / ys) * ys; y <= y1 + 1e-9; y += ys) {
        ctx.strokeStyle = Math.abs(y) < ys * 1e-6 ? palette().gridStrong : palette().grid;
        ctx.beginPath();
        ctx.moveTo(M.l, Y(y));
        ctx.lineTo(M.l + pw, Y(y));
        ctx.stroke();
        ctx.fillStyle = palette().axisText;
        ctx.fillText(fmt(y, ys), M.l - 5, Y(y) + 3);
      }
      ctx.fillStyle = palette().muted;
      ctx.textAlign = 'center';
      ctx.fillText(xLabel, M.l + pw / 2, height - 4);
      ctx.save();
      ctx.translate(11, M.t + ph / 2);
      ctx.rotate(-Math.PI / 2);
      ctx.fillText(yLabel, 0, 0);
      ctx.restore();

      ctx.save();
      ctx.beginPath();
      ctx.rect(M.l, M.t, pw, ph);
      ctx.clip();
      for (const s of series) {
        ctx.strokeStyle = s.color;
        ctx.lineWidth = 1.8;
        ctx.setLineDash(s.dashed ? [6, 4] : []);
        ctx.beginPath();
        s.points.forEach((p, i) => (i === 0 ? ctx.moveTo(X(p[0]), Y(p[1])) : ctx.lineTo(X(p[0]), Y(p[1]))));
        ctx.stroke();
      }
      ctx.restore();
    };
    draw();
    const ro = new ResizeObserver(draw);
    if (wrap.current) ro.observe(wrap.current);
    return () => ro.disconnect();
  }, [series, height, xLabel, yLabel, yInclude]);

  return (
    <div className="rounded border border-slate-800 bg-[var(--surface)] p-3">
      <div className="mb-1 flex flex-wrap items-center justify-between gap-2 text-[11px]">
        <span className="font-semibold uppercase tracking-wider text-slate-400">{title}</span>
        <span className="flex flex-wrap gap-3">
          {series.map((s) => (
            <span key={s.label} className="flex items-center gap-1.5 text-slate-400">
              <svg width="18" height="6">
                <line x1="0" y1="3" x2="18" y2="3" stroke={s.color} strokeWidth="2" strokeDasharray={s.dashed ? '5 3' : undefined} />
              </svg>
              {s.label}
            </span>
          ))}
        </span>
      </div>
      <div ref={wrap}>
        <canvas ref={cv} style={{ width: '100%', height }} />
      </div>
    </div>
  );
}
