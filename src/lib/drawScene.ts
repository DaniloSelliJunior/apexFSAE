// Renderização 2D top-down. A cena é desenhada em COORDENADAS DO MUNDO (metros) com y para cima
// (mesmo sentido de "esquerda do carro"), então não há conversão de sinais espalhada: o ctx já
// vem com translate/scale. Espessuras de linha são divididas pela escala para ficarem em pixels.
import type { VehicleParams, VehicleState } from '../types/telemetry';
import type { Cone, Guide } from './tracks';
import { palette } from './theme';

export interface Camera {
  x: number;
  y: number;
  /** pixels por metro */
  scale: number;
}


const DEG = Math.PI / 180;
/** Escala dos vetores de força: metros desenhados por newton. */
const FORCE_M_PER_N = 1 / 1400;
/** Escala do vetor de velocidade: metros desenhados por m/s. */
const VEL_M_PER_MS = 0.22;

/** Verde (livre) → amarelo → vermelho (no pico da curva Fy×α ou além). */
export function saturationColor(sat: number): string {
  const t = Math.min(Math.max(sat, 0), 1);
  return `hsl(${Math.round(130 * (1 - t))} 85% ${palette().satLightness}%)`;
}

function arrow(ctx: CanvasRenderingContext2D, x0: number, y0: number, x1: number, y1: number, head: number) {
  const dx = x1 - x0;
  const dy = y1 - y0;
  const len = Math.hypot(dx, dy);
  if (len < 1e-6) return;
  const ux = dx / len;
  const uy = dy / len;
  const h = Math.min(head, len * 0.5);
  ctx.beginPath();
  ctx.moveTo(x0, y0);
  ctx.lineTo(x1, y1);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x1 - ux * h - uy * h * 0.5, y1 - uy * h + ux * h * 0.5);
  ctx.lineTo(x1 - ux * h + uy * h * 0.5, y1 - uy * h - ux * h * 0.5);
  ctx.closePath();
  ctx.fill();
}

function drawGrid(ctx: CanvasRenderingContext2D, w: number, h: number, cam: Camera) {
  const px = 1 / cam.scale;
  const halfW = w / 2 / cam.scale;
  const halfH = h / 2 / cam.scale;
  const step = cam.scale >= 10 ? 5 : 10;
  ctx.lineWidth = px;
  ctx.strokeStyle = palette().grid;
  ctx.beginPath();
  for (let x = Math.floor((cam.x - halfW) / step) * step; x <= cam.x + halfW; x += step) {
    ctx.moveTo(x, cam.y - halfH);
    ctx.lineTo(x, cam.y + halfH);
  }
  for (let y = Math.floor((cam.y - halfH) / step) * step; y <= cam.y + halfH; y += step) {
    ctx.moveTo(cam.x - halfW, y);
    ctx.lineTo(cam.x + halfW, y);
  }
  ctx.stroke();
  // eixos do mundo
  ctx.strokeStyle = palette().gridStrong;
  ctx.beginPath();
  ctx.moveTo(cam.x - halfW, 0);
  ctx.lineTo(cam.x + halfW, 0);
  ctx.moveTo(0, cam.y - halfH);
  ctx.lineTo(0, cam.y + halfH);
  ctx.stroke();
}

function drawCar(ctx: CanvasRenderingContext2D, s: VehicleState, p: VehicleParams, scale: number) {
  const px = 1 / scale;
  const L = p.wheelbase_mm / 1000;
  const a = (1 - p.front_weight_dist) * L; // CG → eixo dianteiro
  const b = p.front_weight_dist * L; // CG → eixo traseiro
  const tf = p.track_front_mm / 1000;
  const tr = p.track_rear_mm / 1000;
  const wheelR = p.tire.radius_mm / 1000;
  const wheelW = 0.19;
  const xs = [a, a, -b, -b];
  const ys = [tf / 2, -tf / 2, tr / 2, -tr / 2];

  ctx.save();
  ctx.translate(s.x, s.y);
  ctx.rotate(s.yaw_deg * DEG);

  // chassi
  ctx.beginPath();
  ctx.moveTo(a + 0.6, 0.1);
  ctx.lineTo(a + 0.45, 0.17);
  ctx.lineTo(a - 0.25, 0.3);
  ctx.lineTo(-b + 0.15, 0.34);
  ctx.lineTo(-b - 0.4, 0.22);
  ctx.lineTo(-b - 0.4, -0.22);
  ctx.lineTo(-b + 0.15, -0.34);
  ctx.lineTo(a - 0.25, -0.3);
  ctx.lineTo(a + 0.45, -0.17);
  ctx.lineTo(a + 0.6, -0.1);
  ctx.closePath();
  ctx.fillStyle = palette().car;
  ctx.fill();
  ctx.lineWidth = 1.5 * px;
  ctx.strokeStyle = palette().carEdge;
  ctx.stroke();

  // eixos
  ctx.lineWidth = 2 * px;
  ctx.strokeStyle = palette().axle;
  ctx.beginPath();
  ctx.moveTo(a, ys[0]);
  ctx.lineTo(a, ys[1]);
  ctx.moveTo(-b, ys[2]);
  ctx.lineTo(-b, ys[3]);
  ctx.stroke();

  // rodas + vetores de força
  for (let i = 0; i < 4; i++) {
    const w = s.wheels[i];
    const col = saturationColor(w.saturation);
    ctx.save();
    ctx.translate(xs[i], ys[i]);
    ctx.rotate(w.delta_deg * DEG);
    ctx.fillStyle = palette().tire;
    ctx.strokeStyle = col;
    ctx.lineWidth = 2.5 * px;
    ctx.beginPath();
    ctx.rect(-wheelR, -wheelW / 2, 2 * wheelR, wheelW); // comprimento = diâmetro do pneu
    ctx.fill();
    ctx.stroke();
    // força resultante no referencial da roda
    ctx.strokeStyle = col;
    ctx.fillStyle = col;
    ctx.lineWidth = 3 * px;
    arrow(ctx, 0, 0, w.fx_n * FORCE_M_PER_N, w.fy_n * FORCE_M_PER_N, 10 * px);
    ctx.restore();
  }

  // CG e velocidade
  ctx.fillStyle = palette().cg;
  ctx.beginPath();
  ctx.arc(0, 0, 4 * px, 0, 2 * Math.PI);
  ctx.fill();
  ctx.strokeStyle = palette().cg;
  ctx.lineWidth = 2 * px;
  arrow(ctx, 0, 0, s.vx * VEL_M_PER_MS, s.vy * VEL_M_PER_MS, 9 * px);

  ctx.restore();
}

function drawSteeringGauge(ctx: CanvasRenderingContext2D, s: VehicleState, cx: number, cy: number) {
  const r = 34;
  ctx.save();
  ctx.translate(cx, cy);
  ctx.strokeStyle = palette().carEdge;
  ctx.lineWidth = 5;
  ctx.beginPath();
  ctx.arc(0, 0, r, 0, 2 * Math.PI);
  ctx.stroke();
  // Na tela o eixo y desce: positivo (esquerda) = anti-horário visual = rotação negativa do canvas.
  ctx.rotate(-s.steering_wheel_deg * DEG);
  ctx.lineWidth = 4;
  ctx.beginPath();
  ctx.moveTo(-r, 0);
  ctx.lineTo(r, 0);
  ctx.moveTo(0, 0);
  ctx.lineTo(0, r);
  ctx.stroke();
  ctx.fillStyle = palette().primary;
  ctx.fillRect(-3, -r - 3, 6, 9); // marca das 12 horas
  ctx.restore();
  ctx.fillStyle = palette().text;
  ctx.font = '12px ui-monospace, Menlo, Consolas, monospace';
  ctx.textAlign = 'left';
  ctx.fillText(`${s.steering_wheel_deg.toFixed(0)}°`, cx + r + 14, cy - 4);
  ctx.fillStyle = palette().axisText;
  ctx.fillText(`${s.steering_torque_nm.toFixed(1)} N·m`, cx + r + 14, cy + 12);
}

function drawLegend(ctx: CanvasRenderingContext2D, w: number, h: number, cam: Camera) {
  // barra de escala de 5 m
  const x1 = w - 24;
  const x0 = x1 - 5 * cam.scale;
  const y = h - 28;
  ctx.strokeStyle = palette().axisText;
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(x0, y);
  ctx.lineTo(x1, y);
  ctx.moveTo(x0, y - 4);
  ctx.lineTo(x0, y + 4);
  ctx.moveTo(x1, y - 4);
  ctx.lineTo(x1, y + 4);
  ctx.stroke();
  ctx.fillStyle = palette().axisText;
  ctx.font = '11px ui-monospace, Menlo, Consolas, monospace';
  ctx.textAlign = 'right';
  ctx.fillText('5 m', x1, y - 8);
  // gradiente de saturação
  const gw = 120;
  const gx = w - 24 - gw;
  const gy = h - 64;
  const g = ctx.createLinearGradient(gx, 0, gx + gw, 0);
  for (let i = 0; i <= 10; i++) g.addColorStop(i / 10, saturationColor(i / 10));
  ctx.fillStyle = g;
  ctx.fillRect(gx, gy, gw, 6);
  ctx.fillStyle = palette().axisText;
  ctx.textAlign = 'left';
  ctx.fillText('α/α_pico  0', gx, gy - 6);
  ctx.textAlign = 'right';
  ctx.fillText('≥ 1', gx + gw, gy - 6);
}

export function drawScene(
  ctx: CanvasRenderingContext2D,
  w: number,
  h: number,
  cam: Camera,
  s: VehicleState | null,
  p: VehicleParams | null,
  cones: Cone[],
  guides: Guide[],
  refPath: [number, number][],
  trail: [number, number][],
) {
  ctx.fillStyle = palette().bg;
  ctx.fillRect(0, 0, w, h);

  ctx.save();
  ctx.translate(w / 2, h / 2);
  ctx.scale(cam.scale, -cam.scale);
  ctx.translate(-cam.x, -cam.y);
  const px = 1 / cam.scale;

  drawGrid(ctx, w, h, cam);

  // linha ideal (tracejada)
  ctx.setLineDash([8 * px, 8 * px]);
  ctx.lineWidth = 1.5 * px;
  ctx.strokeStyle = palette().guide;
  for (const g of guides) {
    ctx.beginPath();
    ctx.arc(g.cx, g.cy, g.r, 0, 2 * Math.PI);
    ctx.stroke();
  }
  ctx.setLineDash([]);

  // caminho de referência do piloto
  if (refPath.length > 1) {
    ctx.setLineDash([6 * px, 6 * px]);
    ctx.lineWidth = 2 * px;
    ctx.strokeStyle = palette().refPath;
    ctx.beginPath();
    ctx.moveTo(refPath[0][0], refPath[0][1]);
    for (let i = 1; i < refPath.length; i++) ctx.lineTo(refPath[i][0], refPath[i][1]);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  // rastro
  if (trail.length > 1) {
    ctx.lineWidth = 2 * px;
    ctx.strokeStyle = palette().trail;
    ctx.beginPath();
    ctx.moveTo(trail[0][0], trail[0][1]);
    for (let i = 1; i < trail.length; i++) ctx.lineTo(trail[i][0], trail[i][1]);
    ctx.stroke();
  }

  // cones
  for (const c of cones) {
    ctx.fillStyle = palette().cones[c.color];
    ctx.strokeStyle = palette().bg;
    ctx.lineWidth = 1 * px;
    ctx.beginPath();
    ctx.arc(c.x, c.y, Math.max(0.16, 3.5 * px), 0, 2 * Math.PI);
    ctx.fill();
    ctx.stroke();
  }

  if (s && p) drawCar(ctx, s, p, cam.scale);

  // ponto de lookahead do Pure Pursuit
  if (s && s.lookahead) {
    ctx.strokeStyle = palette().refPath;
    ctx.lineWidth = 1 * px;
    ctx.beginPath();
    ctx.moveTo(s.x, s.y);
    ctx.lineTo(s.lookahead[0], s.lookahead[1]);
    ctx.stroke();
    ctx.fillStyle = palette().refPath;
    ctx.beginPath();
    ctx.arc(s.lookahead[0], s.lookahead[1], 5 * px, 0, 2 * Math.PI);
    ctx.fill();
  }
  ctx.restore();

  // HUD em pixels de tela
  if (s) drawSteeringGauge(ctx, s, 56, h - 56);
  drawLegend(ctx, w, h, cam);
}
