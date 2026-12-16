import { useEffect, useMemo, useRef } from 'react';
import type { ManeuverParams, VehicleParams } from '../types/telemetry';
import { store } from '../lib/store';
import { layoutFor, type TrackId } from '../lib/tracks';
import { drawScene, type Camera } from '../lib/drawScene';
import type { useSteering } from '../hooks/useSteering';

interface Props {
  params: VehicleParams | null;
  track: TrackId;
  maneuver: ManeuverParams;
  follow: boolean;
  refPath: [number, number][];
  steering: ReturnType<typeof useSteering>;
}

export function TrackCanvas({ params, track, maneuver, follow, refPath, steering }: Props) {
  const wrapRef = useRef<HTMLDivElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const layout = useMemo(() => layoutFor(track, maneuver), [track, maneuver]);

  // Tudo que o laço de desenho lê vai por ref: o laço não pode ser recriado a cada render.
  const live = useRef({ params, layout, follow, refPath });
  live.current = { params, layout, follow, refPath };
  const zoom = useRef(1);

  useEffect(() => {
    zoom.current = 1;
  }, [track]);

  useEffect(() => {
    const canvas = canvasRef.current!;
    const wrap = wrapRef.current!;
    const ctx = canvas.getContext('2d')!;
    let w = 0;
    let h = 0;
    let dpr = 1;

    const resize = () => {
      dpr = window.devicePixelRatio || 1;
      w = wrap.clientWidth;
      h = wrap.clientHeight;
      canvas.width = Math.max(1, Math.round(w * dpr));
      canvas.height = Math.max(1, Math.round(h * dpr));
    };
    resize();
    const ro = new ResizeObserver(resize);
    ro.observe(wrap);

    let raf = 0;
    const frame = () => {
      const { params: p, layout: lay, follow: fol, refPath: ref } = live.current;
      const s = store.latest;
      const cam: Camera = fol && s
        ? { x: s.x, y: s.y, scale: 26 * zoom.current }
        : { x: lay.view.x, y: lay.view.y, scale: lay.view.scale * zoom.current };
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      drawScene(ctx, w, h, cam, s, p, lay.cones, lay.guides, ref, store.trail);
      raf = requestAnimationFrame(frame);
    };
    raf = requestAnimationFrame(frame);

    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      zoom.current = Math.min(4, Math.max(0.3, zoom.current * (e.deltaY < 0 ? 1.1 : 1 / 1.1)));
    };
    wrap.addEventListener('wheel', onWheel, { passive: false });

    return () => {
      cancelAnimationFrame(raf);
      ro.disconnect();
      wrap.removeEventListener('wheel', onWheel);
    };
  }, []);

  return (
    <div
      ref={wrapRef}
      className="relative h-full w-full cursor-ew-resize select-none overflow-hidden touch-none"
      {...steering.bind}
    >
      <canvas ref={canvasRef} className="absolute inset-0 h-full w-full" />
      <div className="pointer-events-none absolute left-3 top-3 rounded border border-slate-800 bg-slate-900/85 px-2 py-1 text-[11px] leading-5 text-slate-400">
        arraste ↔ para esterçar · <kbd>Shift</kbd> fino · <kbd>A</kbd>/<kbd>D</kbd> · <kbd>Espaço</kbd> centraliza · roda do mouse = zoom
      </div>
    </div>
  );
}
