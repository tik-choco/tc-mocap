import { expect, it, vi } from 'vitest';
import { drawSkeleton, framing, visible, type DisplayFrame } from './framing';
const full: DisplayFrame = { width: 1000, height: 500, mirrored: false,
  points: [5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 19, 22, 23, 24].map(joint => ({ joint, u: 100, v: 250, score: .5 })) };
it('recognizes full framing, missing feet and absent people', () => {
  expect(framing(full)).toBe('全身が映っています');
  expect(framing({ ...full, points: [] })).toBe('人物が見つかりません');
  for (const joint of [15, 16, 19, 22, 23, 24]) {
    expect(framing({ ...full, points: full.points.filter(p => p.joint !== joint) })).toContain('足が映っていません');
  }
  expect(framing({ ...full, points: full.points.filter(p => p.joint !== 9) })).toBe('全身を画面に入れてください');
});
it('rejects low-confidence, nonfinite and cropped points at documented boundaries', () => {
  const point = full.points[0];
  for (const change of [{ score: .499 }, { score: NaN }, { score: 2 }, { u: Infinity }, { v: NaN }, { u: 19.9 }, { u: 980.1 }, { v: 9.9 }, { v: 490.1 }]) {
    expect(visible({ ...point, ...change }, full)).toBe(false);
  }
  expect(visible({ ...point, u: 20, v: 10 }, full)).toBe(true);
  expect(visible(point, { ...full, width: 0 })).toBe(false);
});
it('mirrors only display coordinates, and clears without drawing when stopped', () => {
  const ctx = { clearRect: vi.fn(), beginPath: vi.fn(), moveTo: vi.fn(), lineTo: vi.fn(), stroke: vi.fn(), arc: vi.fn(), fill: vi.fn(), lineWidth: 0 };
  const canvas = { width: 1000, height: 500, getContext: () => ctx } as unknown as HTMLCanvasElement;
  drawSkeleton(canvas, full);
  expect(ctx.moveTo).toHaveBeenCalledWith(100, 250);
  ctx.moveTo.mockClear();
  drawSkeleton(canvas, { ...full, mirrored: true });
  expect(ctx.moveTo).toHaveBeenCalledWith(900, 250);
  expect(full.points[0].u).toBe(100);
  ctx.moveTo.mockClear(); ctx.arc.mockClear();
  drawSkeleton(canvas);
  expect(ctx.clearRect).toHaveBeenLastCalledWith(0, 0, 1000, 500);
  expect(ctx.moveTo).not.toHaveBeenCalled(); expect(ctx.arc).not.toHaveBeenCalled();
});
it('draws hand details with display-only mirroring while keeping body guidance unchanged', () => {
  const ctx = { clearRect: vi.fn(), beginPath: vi.fn(), moveTo: vi.fn(), lineTo: vi.fn(), stroke: vi.fn(), arc: vi.fn(), fill: vi.fn(), lineWidth: 0 };
  const canvas = { width: 1000, height: 500, getContext: () => ctx } as unknown as HTMLCanvasElement;
  const frame = { ...full, mirrored: true, details: [{ joint: 0, u: 100, v: 200, score: .9 }, { joint: 5, u: 110, v: 180, score: .9 }] };
  drawSkeleton(canvas, frame);
  expect(ctx.moveTo).toHaveBeenCalledWith(900, 200);
  expect(ctx.lineTo).toHaveBeenCalledWith(890, 180);
  expect(frame.details[0].u).toBe(100);
  expect(framing(frame)).toBe(framing(full));
});
