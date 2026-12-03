import { readFileSync } from 'node:fs';
import { expect, it } from 'vitest';
import { JOINT_ALLOWLIST, mapJoints, selectLandmarks } from './joints';

const identity = { a: 1, b: 0, tx: 0, c: 0, d: 1, ty: 0 };
it('maps anatomical left/right and foot_index to FootTip, with no face or fingers', () => {
  const input = Array.from({ length: 33 }, (_, index) => ({ x: index / 100, y: 0.5, z: 10, presence: 0.8, visibility: 0.7 }));
  const selected = selectLandmarks(input);
  const joints = mapJoints(selected, 1000, 500, identity);
  expect(joints.map(j => j.joint)).toEqual([5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 19, 22, 23, 24]);
  expect(joints.find(j => j.joint === 5)?.u).toBeCloseTo(110);
  expect(joints.find(j => j.joint === 6)?.u).toBeCloseTo(120);
  expect(joints.find(j => j.joint === 23)?.u).toBeCloseTo(310);
  expect(selected.map(p => p.index)).toEqual(JOINT_ALLOWLIST.map(([index]) => index));
  expect(selected.every(p => !('z' in p.point))).toBe(true);
  expect(joints.every(j => ![0, 1, 2, 3, 4, 17, 18, 20, 21].includes(j.joint))).toBe(true);
});
it('omits missing and nonfinite observations instead of filling zero', () => {
  expect(mapJoints([], 640, 480, identity)).toEqual([]);
  const input = Array.from({ length: 33 }, () => ({ x: NaN, y: 0, visibility: 1 }));
  input[11] = { x: 0, y: 0, visibility: 1 };
  const joints = mapJoints(selectLandmarks(input), 640, 480, identity);
  expect(joints).toHaveLength(1);
  expect(joints[0]).toMatchObject({ joint: 5, u: 0, v: 0 });
});
it('checks the installed typings and topology reference used for the mapping', () => {
  const typings = readFileSync(new URL('../node_modules/@mediapipe/tasks-vision/vision.d.ts', import.meta.url), 'utf8');
  const docs = readFileSync(new URL('../node_modules/@mediapipe/tasks-vision/README.md', import.meta.url), 'utf8');
  expect(typings).toContain('readonly landmarks: NormalizedLandmark[][]');
  expect(typings).toContain('static POSE_CONNECTIONS: Connection[]');
  expect(docs).toContain('solutions/vision/pose_landmarker/web_js');
  // The JS package has no named pose enum. The official linked topology (not
  // screen position) defines 11=left shoulder, 12=right shoulder, 31/32=foot_index.
  expect(JOINT_ALLOWLIST[0]).toEqual([11, 5]);
  expect(JOINT_ALLOWLIST[1]).toEqual([12, 6]);
});
