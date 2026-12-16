// Controle manual do esterço: arrasto horizontal do mouse (como um volante analógico) e teclado.
//
//   arrastar → esterça (cada 300 px ≈ batente completo; Shift = ×0,3 para ajuste fino)
//   A / ← e D / → → esterço contínuo (120°/s)
//   Espaço → centraliza
//
// O ângulo enviado ao Rust já respeita o batente; o limite de TAXA do volante (900°/s) é aplicado
// no simulador, então um arrasto brusco não vira um degrau ideal.
import { useCallback, useEffect, useRef } from 'react';
import type { PointerEvent as ReactPointerEvent } from 'react';
import { api } from '../lib/api';

const KEY_RATE_DEG_S = 120;
const CENTER_RATE_DEG_S = 360;
const DRAG_PX_FOR_LOCK = 300;
const FINE_FACTOR = 0.3;

const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));

export function useSteering(lockDeg: number, autoCenter: boolean, initialSpeedKmh: number) {
  const angle = useRef(0);
  const speed = useRef(initialSpeedKmh);
  const lastSent = useRef<[number, number] | null>(null);
  const dragging = useRef(false);
  const lastX = useRef(0);
  const keys = useRef({ left: false, right: false });
  const opts = useRef({ lockDeg, autoCenter });
  opts.current = { lockDeg, autoCenter };

  useEffect(() => {
    let raf = 0;
    let last = performance.now();
    const tick = (now: number) => {
      const dt = Math.min((now - last) / 1000, 0.05);
      last = now;
      const { lockDeg: lock, autoCenter: auto } = opts.current;
      if (!dragging.current) {
        const dir = (keys.current.left ? 1 : 0) - (keys.current.right ? 1 : 0);
        if (dir !== 0) {
          angle.current += dir * KEY_RATE_DEG_S * dt;
        } else if (auto) {
          const d = CENTER_RATE_DEG_S * dt;
          angle.current = Math.abs(angle.current) <= d ? 0 : angle.current - Math.sign(angle.current) * d;
        }
      }
      angle.current = clamp(angle.current, -lock, lock);
      const a = Math.round(angle.current * 100) / 100;
      const prev = lastSent.current;
      if (!prev || prev[0] !== a || prev[1] !== speed.current) {
        lastSent.current = [a, speed.current];
        api.setInputs(a, speed.current).catch(() => {});
      }
      raf = requestAnimationFrame(tick);
    };
    raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf);
  }, []);

  useEffect(() => {
    const isSlider = (t: EventTarget | null) =>
      t instanceof HTMLInputElement && (t.type === 'range' || t.type === 'number');
    const down = (e: KeyboardEvent) => {
      if (e.code === 'Space' && !(e.target instanceof HTMLButtonElement)) {
        angle.current = 0;
        e.preventDefault();
        return;
      }
      if (isSlider(e.target)) return; // não rouba as setas dos sliders
      if (e.code === 'ArrowLeft' || e.code === 'KeyA') keys.current.left = true;
      if (e.code === 'ArrowRight' || e.code === 'KeyD') keys.current.right = true;
    };
    const up = (e: KeyboardEvent) => {
      if (e.code === 'ArrowLeft' || e.code === 'KeyA') keys.current.left = false;
      if (e.code === 'ArrowRight' || e.code === 'KeyD') keys.current.right = false;
    };
    const blur = () => (keys.current = { left: false, right: false });
    window.addEventListener('keydown', down);
    window.addEventListener('keyup', up);
    window.addEventListener('blur', blur);
    return () => {
      window.removeEventListener('keydown', down);
      window.removeEventListener('keyup', up);
      window.removeEventListener('blur', blur);
    };
  }, []);

  const onPointerDown = useCallback((e: ReactPointerEvent) => {
    if (e.button !== 0) return;
    dragging.current = true;
    lastX.current = e.clientX;
    (e.currentTarget as HTMLElement).setPointerCapture(e.pointerId);
  }, []);

  const onPointerMove = useCallback((e: ReactPointerEvent) => {
    if (!dragging.current) return;
    const dx = e.clientX - lastX.current;
    lastX.current = e.clientX;
    // Arrastar para a direita esterça para a direita (ângulo negativo).
    const k = e.shiftKey ? FINE_FACTOR : 1;
    angle.current -= (dx / DRAG_PX_FOR_LOCK) * opts.current.lockDeg * k;
  }, []);

  const endDrag = useCallback(() => {
    dragging.current = false;
  }, []);

  /** Muda a velocidade-alvo [km/h]. */
  const setSpeed = useCallback((kmh: number) => {
    speed.current = kmh;
  }, []);

  /** Reinicia a simulação e sincroniza as entradas locais com o backend (que zera o volante). */
  const reset = useCallback(() => {
    angle.current = 0;
    lastSent.current = null;
    return api.reset(speed.current);
  }, []);

  return {
    angleRef: angle,
    setSpeed,
    reset,
    bind: { onPointerDown, onPointerMove, onPointerUp: endDrag, onPointerCancel: endDrag },
  };
}
