import { create } from '@bufbuild/protobuf';
import { JointObservationSchema, type JointObservation } from './gen/mocap/v1/mocap_pb';
import { transformPoint, type Affine } from './coordinates';

// MediaPipe indices name the person's anatomical left/right, never the viewer's.
// vision.d.ts defines normalized landmarks and POSE_CONNECTIONS, but no named
// pose enum. README links the official topology; that topology supplies names.
export const JOINT_ALLOWLIST = [
  [11, 5], [12, 6], [13, 7], [14, 8], [15, 9], [16, 10],
  [23, 11], [24, 12], [25, 13], [26, 14], [27, 15], [28, 16],
  [29, 19], [30, 22], [31, 23], [32, 24],
] as const;

/** Minimal model data retained locally; z/world/segmentation are discarded. */
export interface Landmark2D { x: number; y: number; visibility?: number; presence?: number }
export interface SelectedLandmark { index: number; point: Landmark2D }

/** Retain only the body and foot allowlist before crossing the worker boundary. */
export function selectLandmarks(landmarks: Landmark2D[]): { index: number; point: Landmark2D }[] {
  return JOINT_ALLOWLIST.flatMap(([index]) => {
    const p = landmarks[index];
    return p ? [{ index, point: { x: p.x, y: p.y, visibility: p.visibility, presence: p.presence } }] : [];
  });
}

/** Convert normalized 2D output to semantic joints in unmirrored source pixels. */
export function mapJoints(selected: ReturnType<typeof selectLandmarks>, width: number, height: number, affine: Affine): JointObservation[] {
  return mapObservations(selected, JOINT_ALLOWLIST, width, height, affine);
}

/** Shared score validation and source-pixel mapping for body and detail points. */
export function mapObservations(selected: SelectedLandmark[], mapping: readonly (readonly [number, number])[], width: number, height: number, affine: Affine): JointObservation[] {
  return mapping.flatMap(([index, joint]) => {
    const p = selected.find(value => value.index === index)?.point;
    if (!p || !Number.isFinite(p.x) || !Number.isFinite(p.y)) return [];
    const score = p.presence ?? p.visibility;
    if (score === undefined || !Number.isFinite(score) || score < 0 || score > 1) return [];
    const { u, v } = transformPoint(affine, p.x * width, p.y * height);
    if (!Number.isFinite(u) || !Number.isFinite(v)) return [];
    return [create(JointObservationSchema, { joint, u, v, score,
      visibility: p.visibility !== undefined && Number.isFinite(p.visibility) && p.visibility >= 0 && p.visibility <= 1 ? p.visibility : undefined,
    })];
  });
}
