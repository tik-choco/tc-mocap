import { expect, it } from 'vitest';
import { assignHands, mapDetails, selectDetails } from './details';
import { cropToImage } from './coordinates';
import { mapJoints, selectLandmarks, type Landmark2D } from './joints';

const affine = { a: 1, b: 0, tx: 0, c: 0, d: 1, ty: 0 };
const pose = Array.from({ length: 33 }, (_, i) => ({ x: i / 100, y: .4, presence: .8, visibility: .7 }));
function hand(x: number, y: number): Landmark2D[] {
  return Array.from({ length: 21 }, (_, i) => ({ x: x + (i ? (i % 5 - 2) * .01 : 0), y: y - i * .004 }));
}
it('copies the exact anatomical face and cheap palm allowlist without z, chin, bridge or thumbs', () => {
  const selected = selectDetails(pose.map(p => ({ ...p, z: 3 })));
  const mapped = mapDetails(selected, [], 1000, 500, affine);
  expect(selected.every(p => !('z' in p.point))).toBe(true);
  expect(mapped.map(p => p.joint)).toEqual([42, 43, 44, 45, 46, 47, 49, 0, 5, 17, 21, 26, 38]);
  for (const [id, index] of [[42, 1], [43, 3], [44, 4], [45, 6], [46, 9], [47, 10], [49, 0], [0, 15], [21, 16]]) {
    expect(mapped.find(p => p.joint === id)).toMatchObject({ u: index * 10, v: 200, visibility: .7, score: id < 42 ? .4 : .8 });
  }
  expect(mapJoints(selectLandmarks(pose), 1000, 500, affine).find(p => p.joint === 9)?.u).toBe(mapped.find(p => p.joint === 0)?.u);
});
it('uses the same affine and score/visibility validation as body joints', () => {
  const points = selectDetails(pose);
  points[0].point.x = NaN;
  points[1].point.presence = Infinity;
  points[2].point.presence = -1;
  points[3].point.visibility = NaN;
  const transform = { a: 0, b: -1, tx: 500, c: 1, d: 0, ty: 0 };
  const details = mapDetails(points, [], 1000, 500, transform);
  expect(details.some(p => [42, 43, 44].includes(p.joint))).toBe(false);
  expect(details.find(p => p.joint === 45)).toMatchObject({ u: 300, v: 60, score: .8 });
  expect(details.find(p => p.joint === 45)?.visibility).toBeUndefined();
  expect(mapDetails([], [], 1000, 500, affine)).toEqual([]);
});
it('replaces three approximate palm points with 21 full points for only the assigned side', () => {
  const points = selectDetails(pose);
  const hands = assignHands([hand(.15, .4)], points, 1000, 500);
  const details = mapDetails(points, hands, 1000, 500, affine);
  expect(details.filter(p => p.joint < 21)).toHaveLength(21);
  expect(details.find(p => p.joint === 0)?.score).toBe(.8);
  expect(details.find(p => p.joint === 21)?.score).toBe(.4);
  expect(new Set(details.map(p => p.joint)).size).toBe(details.length);
});
it.each([0, 90, 180, 270] as const)('assigns anatomical sides before affine rotation %i and mirrored display', rotation => {
  const points = selectDetails(pose);
  points.find(p => p.index === 0)!.point = { x: .8, y: .5, presence: .9 };
  points.find(p => p.index === 21)!.point = { x: .2, y: .5, presence: .8 };
  const rotate = (p: Landmark2D): Landmark2D => {
    if (rotation === 90) return { ...p, x: 1 - p.y, y: p.x };
    if (rotation === 180) return { ...p, x: 1 - p.x, y: 1 - p.y };
    if (rotation === 270) return { ...p, x: p.y, y: 1 - p.x };
    return { ...p };
  };
  const rotatedPose = points.map(p => ({ ...p, point: rotate(p.point) }));
  const detected = [hand(.2, .5), hand(.8, .5)].map(h => h.map(rotate)); // Reverse detection order; no labels.
  const width = rotation % 180 ? 500 : 1000, height = rotation % 180 ? 1000 : 500;
  const hands = assignHands(detected, rotatedPose, width, height);
  expect(hands.find(p => p.index === 0)?.point).toMatchObject(rotate({ x: .8, y: .5 }));
  expect(hands.find(p => p.index === 21)?.point).toMatchObject(rotate({ x: .2, y: .5 }));
  const transform = cropToImage({ sourceWidth: 1000, sourceHeight: 500, modelWidth: width, modelHeight: height, rotation });
  const details = mapDetails(rotatedPose, hands, width, height, transform);
  const copy = structuredClone(details);
  // CSS mirror changes only the displayed x, never which side was sent.
  const mirrored = details.map(p => ({ ...p, u: 1000 - p.u }));
  expect(mirrored.map(p => p.joint)).toEqual(details.map(p => p.joint));
  expect(details).toEqual(copy);
  expect(hands.find(p => p.index === 0)?.point).toMatchObject(rotate({ x: .8, y: .5 }));
});
it('rejects distant, missing, ambiguous and low-confidence wrists, invalid hands and duplicate sides', () => {
  const points = selectDetails(pose);
  expect(assignHands([hand(.9, .9)], points, 1000, 500)).toEqual([]);
  expect(assignHands([hand(.15, .4)], [], 1000, 500)).toEqual([]);
  expect(assignHands([hand(.15, .4).slice(1)], points, 1000, 500)).toEqual([]);
  expect(assignHands([hand(.15, .4).map(p => ({ ...p, x: NaN }))], points, 1000, 500)).toEqual([]);
  for (const point of points) if (point.index < 42) point.point.presence = .49;
  expect(assignHands([hand(.15, .4)], points, 1000, 500)).toEqual([]);
  const wrists = [0, 21].map(index => ({ index, point: { x: .5, y: .5, presence: .9 } }));
  expect(assignHands([hand(.5, .5)], wrists, 1000, 500)).toEqual([]);
  wrists[1].point.x = .9;
  const assigned = assignHands([hand(.5, .5), hand(.501, .5)], wrists, 1000, 500);
  expect(assigned).toHaveLength(21);
  expect(assigned.every(p => p.index < 21)).toBe(true);
});
