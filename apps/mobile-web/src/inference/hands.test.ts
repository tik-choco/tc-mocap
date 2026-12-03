import type { HandLandmarker, ImageSource } from '@mediapipe/tasks-vision';
import { expect, it, vi } from 'vitest';
import { HandInference } from './hands';

const input = {} as ImageSource;
const pose = [{ index: 0, point: { x: .5, y: .5, presence: .9 } }];
const landmarks = [Array.from({ length: 21 }, (_, i) => ({ x: .5 + i * .002, y: .5 - i * .004 }))];
const result = { landmarks, worldLandmarks: [], handedness: [], handednesses: [] };
type Model = Pick<HandLandmarker, 'detectForVideo' | 'close'>;
function setup(cost = 0) {
  let now = 0;
  const detect = vi.fn(() => { now += cost; return result; });
  const model: Model = { detectForVideo: detect, close: vi.fn() };
  const load = vi.fn(async () => model);
  const runner = new HandInference(load, () => now);
  const run = (timestamp: number, enabled = true, context = '1', poseMs = 5, budgetMs = 33) =>
    runner.run(input, timestamp, pose, 1000, 500, enabled, context, poseMs, budgetMs);
  return { runner, run, load, detect, model };
}
it('loads lazily only after opt-in and never blocks body while loading', async () => {
  const { run, load, detect } = setup();
  expect(run(0, false).hands).toEqual([]);
  expect(load).not.toHaveBeenCalled();
  expect(run(1).hands).toEqual([]);
  expect(load).toHaveBeenCalledOnce(); expect(detect).not.toHaveBeenCalled();
  await Promise.resolve(); await Promise.resolve();
  expect(run(2).hands).toHaveLength(21);
  expect(detect).toHaveBeenCalledOnce();
});
it('throttles over-budget inference and reuses only results younger than 100ms', async () => {
  const { run, detect } = setup(50);
  run(0); await Promise.resolve(); await Promise.resolve();
  expect(run(1).hands).toHaveLength(21); // 55ms total -> every 2 frames.
  expect(run(31).hands).toHaveLength(21);
  expect(detect).toHaveBeenCalledOnce();
  expect(run(101).hands).toHaveLength(21); // Next actual detection replaces the cache.
  expect(detect).toHaveBeenCalledTimes(2);
  expect(run(196).hands).toEqual([]); // Cached age 95 + current pose 5 = 100.
  expect(detect).toHaveBeenCalledTimes(2);
});
it('omits even a new result when total inference is already 100ms old', async () => {
  const { run } = setup(100);
  run(0); await Promise.resolve(); await Promise.resolve();
  expect(run(1).hands).toEqual([]);
});
it('clears cache on geometry/control changes and immediately releases a disabled model', async () => {
  const { run, detect, model } = setup(60);
  run(0); await Promise.resolve(); await Promise.resolve();
  run(1);
  run(30, true, '2');
  expect(detect).toHaveBeenCalledTimes(2);
  expect(run(40, false).hands).toEqual([]);
  expect(model.close).toHaveBeenCalledOnce();
});
it('isolates optional model and detection failures and retries only after off/on', async () => {
  const load = vi.fn<() => Promise<Model>>().mockRejectedValue(new Error('Missing local asset'));
  const runner = new HandInference(load);
  const run = (enabled = true) => runner.run(input, 1, pose, 1000, 500, enabled, '1', 5, 33);
  run(); await Promise.resolve(); await Promise.resolve(); await Promise.resolve();
  expect(run()).toEqual({ hands: [], handsUnavailable: true });
  expect(load).toHaveBeenCalledOnce();
  run(false); run(); expect(load).toHaveBeenCalledTimes(2);
  const setupDetect = setup();
  setupDetect.run(0); await Promise.resolve(); await Promise.resolve();
  setupDetect.detect.mockImplementation(() => { throw new Error('Local detection failure'); });
  expect(setupDetect.run(1)).toEqual({ hands: [], handsUnavailable: true });
  expect(setupDetect.model.close).toHaveBeenCalledOnce();
});
it('closes a late model after disabling during initialization', async () => {
  let resolve!: (model: Model) => void;
  const model: Model = { close: vi.fn(), detectForVideo: vi.fn() };
  const runner = new HandInference(() => new Promise<Model>(done => { resolve = done; }));
  runner.run(input, 0, pose, 1000, 500, true, '1', 5, 33);
  runner.close(); resolve(model); await Promise.resolve();
  expect(model.close).toHaveBeenCalledOnce();
  expect(model.detectForVideo).not.toHaveBeenCalled();
});
