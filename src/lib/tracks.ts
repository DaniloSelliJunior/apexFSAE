// Geometria das pistas, no MESMO referencial da simulação: o carro nasce em (0,0) apontando
// para +x, y positivo à esquerda.
//
// As posições dos cones são APROXIMADAS (espaçamento ~3 m) para dar referência visual; confira
// o regulamento vigente da competição antes de usar a pista para qualquer decisão.

import type { ManeuverParams } from '../types/telemetry';

export type TrackId = 'skidpad' | 'slalom' | 'free';

export interface Cone {
  x: number;
  y: number;
  color: 'blue' | 'yellow' | 'orange';
}

/** Círculo guia tracejado (linha ideal de trajetória). */
export interface Guide {
  cx: number;
  cy: number;
  r: number;
}

export interface TrackLayout {
  cones: Cone[];
  guides: Guide[];
  /** Centro e escala (px/m) da câmera quando não está seguindo o carro. */
  view: { x: number; y: number; scale: number };
}


function ring(cx: number, cy: number, r: number, spacing: number, color: Cone['color']): Cone[] {
  const n = Math.round((2 * Math.PI * r) / spacing);
  const out: Cone[] = [];
  for (let i = 0; i < n; i++) {
    const a = (2 * Math.PI * (i + 0.5)) / n;
    out.push({ x: cx + r * Math.cos(a), y: cy + r * Math.sin(a), color });
  }
  return out;
}

function skidpad(R: number, width: number): TrackLayout {
  // Dois círculos tangentes na origem: esquerdo (centro em +y) e direito (centro em −y).
  // Cones a ±largura/2 da trajetória (FSAE: 15,25 m e 21,25 m de diâmetro para R = 9,125 m).
  const cones: Cone[] = [];
  for (const cy of [R, -R]) {
    cones.push(...ring(0, cy, R - width / 2, 3, 'yellow'), ...ring(0, cy, R + width / 2, 3, 'blue'));
  }
  // Corredor de entrada/saída: sem cones perto do ponto de tangência.
  return {
    cones: cones.filter((c) => Math.abs(c.x) > 2.5),
    guides: [
      { cx: 0, cy: R, r: R },
      { cx: 0, cy: -R, r: R },
    ],
    view: { x: 0, y: 0, scale: Math.min(14, 300 / (R + width)) },
  };
}

function slalom(spacing: number, n = 8): TrackLayout {
  const cones: Cone[] = [];
  for (let i = 1; i <= n; i++) cones.push({ x: spacing * i, y: 0, color: 'orange' });
  return { cones, guides: [], view: { x: (spacing * (n + 1)) / 2, y: 0, scale: 11 } };
}

export function layoutFor(track: TrackId, m: ManeuverParams): TrackLayout {
  switch (track) {
    case 'skidpad':
      return skidpad(m.skidpad_radius_m, m.skidpad_width_m);
    case 'slalom':
      return slalom(m.slalom_spacing_m, m.slalom_cones);
    default:
      return { cones: [], guides: [], view: { x: 0, y: 0, scale: 14 } };
  }
}
