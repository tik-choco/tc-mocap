import { mapObservations, type Landmark2D, type SelectedLandmark } from './joints';
import type { Affine } from './coordinates';

// Same anatomical sides as JOINT_ALLOWLIST (15 left wrist, 16 right wrist).
export const POSE_DETAIL_MAP = [
  [1, 42], [3, 43], [4, 44], [6, 45], [9, 46], [10, 47], [0, 49],
  [15, 0], [19, 5], [17, 17], [16, 21], [20, 26], [18, 38],
] as const;

/** Copy just the supported face and approximate palm points; no z or model objects. */
export function selectDetails(landmarks: Landmark2D[]): SelectedLandmark[] {
  return POSE_DETAIL_MAP.flatMap(([index, id]) => {
    const p = landmarks[index];
    return p ? [{ index: id, point: { x: p.x, y: p.y, presence: p.presence, visibility: p.visibility } }] : [];
  });
}

/** Full hand detections replace the cheap palm approximation for their side. */
export function mapDetails(pose: SelectedLandmark[], hands: SelectedLandmark[], width: number, height: number, affine: Affine) {
  const fullSides = new Set(hands.map(p => Math.floor(p.index / 21)));
  const approximate = mapObservations(pose.filter(p => p.index >= 42 || !fullSides.has(Math.floor(p.index / 21))),
    pose.map(p => [p.index, p.index] as const), width, height, affine);
  for (const point of approximate) if (point.joint < 42) point.score *= .5;
  return [...approximate, ...mapObservations(hands, hands.map(p => [p.index, p.index] as const), width, height, affine)];
}

/** Assign at most two hands by wrist distance in unmirrored image pixels. */
export function assignHands(detections: Landmark2D[][], pose: SelectedLandmark[], width: number, height: number): SelectedLandmark[] {
  const distance = (a: Landmark2D, b: Landmark2D) => Math.hypot((a.x - b.x) * width, (a.y - b.y) * height);
  const valid = (p: Landmark2D | undefined): p is Landmark2D => !!p && Number.isFinite(p.x) && Number.isFinite(p.y);
  const candidates: { hand: number; side: number; distance: number; score: number }[] = [];
  if (!(width > 0 && height > 0)) return [];
  for (const [hand, points] of detections.slice(0, 2).entries()) {
    if (points.length !== 21 || !points.every(valid)) continue;
    const size = Math.max(distance(points[0], points[9]), distance(points[5], points[17]));
    if (!(size > 1)) continue;
    // Do not use handedness labels: they assume a mirrored selfie input.
    for (const side of [0, 1]) {
      const wrist = pose.find(p => p.index === side * 21)?.point;
      const score = wrist?.presence ?? wrist?.visibility;
      if (!valid(wrist) || score === undefined || !Number.isFinite(score) || score < .5 || score > 1) continue;
      const d = distance(points[0], wrist);
      if (d <= 1.5 * size) candidates.push({ hand, side, distance: d, score });
    }
  }
  // Choose each hand's nearest wrist first; collisions keep the nearer hand.
  const nearest = detections.slice(0, 2).flatMap((_, hand) => {
    const values = candidates.filter(p => p.hand === hand).sort((a, b) => a.distance - b.distance);
    // Ambiguous coincident wrists cannot establish an anatomical side.
    return values.length && (values.length === 1 || values[1].distance - values[0].distance > 1) ? [values[0]] : [];
  }).sort((a, b) => a.distance - b.distance);
  const sides = new Set<number>();
  return nearest.flatMap(({ hand, side, score }) => {
    if (sides.has(side)) return [];
    sides.add(side);
    // Hand landmarks have no useful per-point visibility; use the matched pose wrist score.
    return detections[hand].map((p, index) => ({ index: side * 21 + index, point: { x: p.x, y: p.y, presence: score } }));
  });
}
