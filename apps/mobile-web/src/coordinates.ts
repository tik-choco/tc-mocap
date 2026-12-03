import { Orientation, type Affine2D } from './gen/mocap/v1/mocap_pb';

export type Rotation = 0 | 90 | 180 | 270;
export type Affine = Pick<Affine2D, 'a' | 'b' | 'tx' | 'c' | 'd' | 'ty'>;

/** Describe explicit preprocessing, separate from optional CSS preview mirroring. */
export interface ImageTransform {
  sourceWidth: number;
  sourceHeight: number;
  modelWidth: number;
  modelHeight: number;
  rotation: Rotation;
  inputMirrored?: boolean;
  previewMirrored?: boolean;
  crop?: { x: number; y: number; width: number; height: number };
  content?: { x: number; y: number; width: number; height: number };
}

/** Map model input pixels through letterbox, crop and inverse rotation to source. */
export function cropToImage(t: ImageTransform): Affine {
  const { sourceWidth: w, sourceHeight: h, modelWidth: mw, modelHeight: mh } = t;
  const rotated = t.rotation === 90 || t.rotation === 270;
  const crop = t.crop ?? { x: 0, y: 0, width: rotated ? h : w, height: rotated ? w : h };
  const content = t.content ?? { x: 0, y: 0, width: mw, height: mh };
  if (![w, h, mw, mh, crop.width, crop.height, content.width, content.height].every(v => Number.isFinite(v) && v > 0) ||
      ![crop.x, crop.y, content.x, content.y].every(Number.isFinite)) throw new Error('画像変換が不正です。');
  const sx = crop.width / content.width;
  const sy = crop.height / content.height;
  const a = t.inputMirrored ? -sx : sx;
  const tx = crop.x + (t.inputMirrored ? crop.width + sx * content.x : -sx * content.x);
  const ty = crop.y - sy * content.y;
  switch (t.rotation) {
    case 0: return { a, b: 0, tx, c: 0, d: sy, ty };
    case 90: return { a: 0, b: sy, tx: ty, c: -a, d: 0, ty: h - tx };
    case 180: return { a: -a, b: 0, tx: w - tx, c: 0, d: -sy, ty: h - ty };
    case 270: return { a: 0, b: -sy, tx: w - ty, c: a, d: 0, ty: tx };
  }
}

/** Apply a row-major 2x3 affine. */
export function transformPoint(affine: Affine, x: number, y: number): { u: number; v: number } {
  return { u: affine.a * x + affine.b * y + affine.tx, v: affine.c * x + affine.d * y + affine.ty };
}

/** Map screen rotation metadata; the browser source itself stays unmirrored. */
export function orientation(angle: number): Orientation {
  const normalized = ((angle % 360) + 360) % 360;
  return normalized === 90 ? Orientation.ORIENTATION_90 : normalized === 180 ? Orientation.ORIENTATION_180 :
    normalized === 270 ? Orientation.ORIENTATION_270 : Orientation.ORIENTATION_0;
}
