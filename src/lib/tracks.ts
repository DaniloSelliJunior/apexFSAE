// Geometria das pistas, no MESMO referencial da simulação: o carro nasce em (0,0) apontando
// para +x, y positivo à esquerda.
//
// As posições dos cones são APROXIMADAS (espaçamento ~3 m) para dar referência visual; confira
// o regulamento vigente da competição antes de usar a pista para qualquer decisão.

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

/** Raio da trajetória do Skidpad [m] (círculo de 18,25 m de diâmetro). */
export const SKIDPAD_R = 9.125;
const SKIDPAD_INNER = 7.625; // círculo interno (15,25 m)
const SKIDPAD_OUTER = 10.625; // círculo externo (21,25 m)

function ring(cx: number, cy: number, r: number, spacing: number, color: Cone['color']): Cone[] {
  const n = Math.round((2 * Math.PI * r) / spacing);
  const out: Cone[] = [];
  for (let i = 0; i < n; i++) {
    const a = (2 * Math.PI * (i + 0.5)) / n;
    out.push({ x: cx + r * Math.cos(a), y: cy + r * Math.sin(a), color });
  }
  return out;
}

function skidpad(): TrackLayout {
  // Dois círculos tangentes na origem: esquerdo (centro em +y) e direito (centro em −y).
  const cones: Cone[] = [];
  for (const cy of [SKIDPAD_R, -SKIDPAD_R]) {
    cones.push(...ring(0, cy, SKIDPAD_INNER, 3, 'yellow'), ...ring(0, cy, SKIDPAD_OUTER, 3, 'blue'));
  }
  // Corredor de entrada/saída: sem cones perto do ponto de tangência.
  return {
    cones: cones.filter((c) => Math.abs(c.x) > 2.5),
    guides: [
      { cx: 0, cy: SKIDPAD_R, r: SKIDPAD_R },
      { cx: 0, cy: -SKIDPAD_R, r: SKIDPAD_R },
    ],
    view: { x: 0, y: 0, scale: 14 },
  };
}

function slalom(spacing: number, n = 8): TrackLayout {
  const cones: Cone[] = [];
  for (let i = 1; i <= n; i++) cones.push({ x: spacing * i, y: 0, color: 'orange' });
  return { cones, guides: [], view: { x: (spacing * (n + 1)) / 2, y: 0, scale: 11 } };
}

export function layoutFor(track: TrackId, slalomSpacing: number): TrackLayout {
  switch (track) {
    case 'skidpad':
      return skidpad();
    case 'slalom':
      return slalom(slalomSpacing);
    default:
      return { cones: [], guides: [], view: { x: 0, y: 0, scale: 14 } };
  }
}
