import { copy } from './copy';
/** Display-only semantic joints in unmirrored source-image pixels. */
export interface DisplayPoint { joint: number; u: number; v: number; score: number }
export interface DisplayFrame { points: readonly DisplayPoint[]; details?: readonly DisplayPoint[]; width: number; height: number; mirrored: boolean }

// Score >= 0.5 is a display heuristic, not a calibrated probability. A 2% edge
// margin rejects cropped points. Both ankles, heels and foot tips are required.
export function visible(point: DisplayPoint, frame: DisplayFrame): boolean {
  return Number.isFinite(point.score) && point.score >= .5 && point.score <= 1 &&
    Number.isFinite(point.u) && Number.isFinite(point.v) && frame.width > 0 && frame.height > 0 &&
    point.u >= frame.width * .02 && point.u <= frame.width * .98 &&
    point.v >= frame.height * .02 && point.v <= frame.height * .98;
}

/** Local framing guidance; this does not measure tracking accuracy. */
export function framing(frame: DisplayFrame): string {
  const seen = new Set(frame.points.filter(point => visible(point, frame)).map(point => point.joint));
  if (![5, 6, 11, 12].some(joint => seen.has(joint))) return copy.noPerson.ja;
  if (![15, 16, 19, 22, 23, 24].every(joint => seen.has(joint))) return copy.feetMissing.ja;
  if (![5, 6, 9, 10, 11, 12].every(joint => seen.has(joint))) return copy.fullBodyNeeded.ja;
  return copy.fullBodyVisible.ja;
}

const bones = [[5, 6], [5, 7], [7, 9], [6, 8], [8, 10], [5, 11], [6, 12], [11, 12],
  [11, 13], [13, 15], [12, 14], [14, 16], [15, 19], [19, 23], [16, 22], [22, 24]];

/** Source aspect ratio matches the contained video; mirroring is display-only. */
export function drawSkeleton(canvas: HTMLCanvasElement, frame?: DisplayFrame): void {
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  if (!frame) return;
  canvas.width = frame.width; canvas.height = frame.height;
  const points = new Map(frame.points.filter(point => visible(point, frame)).map(point => [point.joint, point]));
  const x = (point: DisplayPoint) => frame.mirrored ? frame.width - point.u : point.u;
  ctx.strokeStyle = '#50ffca'; ctx.fillStyle = '#50ffca';
  ctx.lineWidth = Math.max(3, frame.width / 200);
  for (const [a, b] of bones) {
    const from = points.get(a), to = points.get(b);
    if (!from || !to) continue;
    ctx.beginPath(); ctx.moveTo(x(from), from.v); ctx.lineTo(x(to), to.v); ctx.stroke();
  }
  for (const point of points.values()) {
    ctx.beginPath(); ctx.arc(x(point), point.v, ctx.lineWidth * 1.3, 0, Math.PI * 2); ctx.fill();
  }
  const details = new Map((frame.details ?? []).filter(point => point.joint < 42 && visible(point, frame)).map(p => [p.joint, p]));
  ctx.strokeStyle = '#ffcf66'; ctx.fillStyle = '#ffcf66';
  ctx.lineWidth = Math.max(1, frame.width / 400);
  for (const offset of [0, 21]) {
    for (const chain of [[0, 1, 2, 3, 4], [0, 5, 6, 7, 8], [5, 9, 10, 11, 12], [9, 13, 14, 15, 16], [13, 17, 18, 19, 20], [0, 17]]) {
      for (let i = 1; i < chain.length; i++) {
        const a = details.get(offset + chain[i - 1]), b = details.get(offset + chain[i]);
        if (!a || !b) continue;
        ctx.beginPath(); ctx.moveTo(x(a), a.v); ctx.lineTo(x(b), b.v); ctx.stroke();
      }
    }
  }
  for (const point of details.values()) {
    ctx.beginPath(); ctx.arc(x(point), point.v, ctx.lineWidth * 1.5, 0, Math.PI * 2); ctx.fill();
  }
}
