// Curva Fy × α: mostra ONDE cada roda está trabalhando na curva do pneu.
// As curvas vêm do Rust (get_tire_curves), uma por carga vertical atual de cada roda, então o
// código de pneu não é duplicado no TypeScript. Os pontos vêm da telemetria; um ponto abaixo
// da própria curva indica atrito combinado (a força longitudinal "roubou" força lateral).
import { useEffect, useRef } from 'react';
import { api } from '../lib/api';
import { store } from '../lib/store';
import { palette } from '../lib/theme';

const NAMES = ['FL', 'FR', 'RL', 'RR'];
const HEIGHT = 210;
const A_MAX = 20; // °
const M = { l: 46, r: 10, t: 8, b: 24 };

export function TireChart() {
  const wrapRef = useRef<HTMLDivElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const curves = useRef<[number, number][][]>([]);

  useEffect(() => {
    const wrap = wrapRef.current!;
    const canvas = canvasRef.current!;
    const ctx = canvas.getContext('2d')!;
    let alive = true;

    const fetchCurves = () => {
      const s = store.latest;
      if (!s) return;
      api.getTireCurves(s.wheels.map((w) => w.fz_n)).then(
        (c) => {
          if (alive) curves.current = c;
        },
        () => {},
      );
    };

    const draw = () => {
      const dpr = window.devicePixelRatio || 1;
      const w = Math.max(200, wrap.clientWidth);
      if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(HEIGHT * dpr)) {
        canvas.width = Math.round(w * dpr);
        canvas.height = Math.round(HEIGHT * dpr);
      }
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, HEIGHT);

      const cs = curves.current;
      const peak = cs.reduce((m, c) => c.reduce((mm, p) => Math.max(mm, Math.abs(p[1])), m), 0);
      const yMax = Math.max(600, Math.ceil((peak * 1.15) / 200) * 200);
      const pw = w - M.l - M.r;
      const ph = HEIGHT - M.t - M.b;
      const X = (a: number) => M.l + ((a + A_MAX) / (2 * A_MAX)) * pw;
      const Y = (f: number) => M.t + (1 - (f + yMax) / (2 * yMax)) * ph;

      // grade e eixos
      ctx.font = '10px ui-monospace, Menlo, Consolas, monospace';
      ctx.fillStyle = palette().axisText;
      ctx.strokeStyle = palette().grid;
      ctx.lineWidth = 1;
      ctx.textAlign = 'center';
      for (let a = -A_MAX; a <= A_MAX; a += 10) {
        ctx.beginPath();
        ctx.moveTo(X(a), M.t);
        ctx.lineTo(X(a), M.t + ph);
        ctx.stroke();
        ctx.fillText(`${a}`, X(a), HEIGHT - 8);
      }
      ctx.textAlign = 'right';
      for (const f of [-yMax, -yMax / 2, 0, yMax / 2, yMax]) {
        ctx.beginPath();
        ctx.moveTo(M.l, Y(f));
        ctx.lineTo(M.l + pw, Y(f));
        ctx.strokeStyle = f === 0 ? palette().gridStrong : palette().grid;
        ctx.stroke();
        ctx.fillText(`${Math.round(f)}`, M.l - 5, Y(f) + 3);
      }

      // curvas
      ctx.save();
      ctx.beginPath();
      ctx.rect(M.l, M.t, pw, ph);
      ctx.clip();
      cs.forEach((c, i) => {
        ctx.strokeStyle = palette().wheels[i] + '99';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        c.forEach((p, k) => (k === 0 ? ctx.moveTo(X(p[0]), Y(p[1])) : ctx.lineTo(X(p[0]), Y(p[1]))));
        ctx.stroke();
      });

      // pontos de operação
      const s = store.latest;
      if (s) {
        s.wheels.forEach((wh, i) => {
          ctx.fillStyle = palette().wheels[i];
          ctx.strokeStyle = palette().bg;
          ctx.lineWidth = 1.5;
          ctx.beginPath();
          ctx.arc(X(wh.alpha_deg), Y(wh.fy_n), 4.5, 0, 2 * Math.PI);
          ctx.fill();
          ctx.stroke();
        });
      }
      ctx.restore();
    };

    fetchCurves();
    const id1 = window.setInterval(fetchCurves, 300);
    const id2 = window.setInterval(draw, 50);
    return () => {
      alive = false;
      window.clearInterval(id1);
      window.clearInterval(id2);
    };
  }, []);

  return (
    <div className="px-4 pt-3">
      <div className="mb-1 flex items-center justify-between text-[11px]">
        <span className="font-semibold uppercase tracking-wider text-slate-400">
          Curva Fy × α <span className="font-normal normal-case text-slate-600">[N × °]</span>
        </span>
        <span className="flex gap-2.5">
          {NAMES.map((n, i) => (
            <span key={n} className="flex items-center gap-1 text-slate-400">
              <i className="inline-block h-2 w-2 rounded-full" style={{ background: palette().wheels[i] }} />
              {n}
            </span>
          ))}
        </span>
      </div>
      <div ref={wrapRef}>
        <canvas ref={canvasRef} style={{ width: '100%', height: HEIGHT }} />
      </div>
    </div>
  );
}
