import { describe, expect, it } from 'vitest';
import { cropToImage, orientation, transformPoint, type Rotation } from './coordinates';
import { Orientation } from './gen/mocap/v1/mocap_pb';

describe('unmirrored source coordinates', () => {
  for (const rotation of [0, 90, 180, 270] as Rotation[]) {
    for (const inputMirrored of [false, true]) {
      for (const previewMirrored of [false, true]) {
        it(`reverses ${rotation} degrees / input mirror ${inputMirrored} / preview ${previewMirrored}`, () => {
          const w = 640, h = 480, u = 160, v = 90;
          const rotated = rotation === 90 || rotation === 270;
          const mw = rotated ? h : w, mh = rotated ? w : h;
          const point = rotation === 0 ? [u, v] : rotation === 90 ? [h - v, u] :
            rotation === 180 ? [w - u, h - v] : [v, w - u];
          const x = inputMirrored ? mw - point[0] : point[0];
          const affine = cropToImage({ sourceWidth: w, sourceHeight: h, modelWidth: mw, modelHeight: mh,
            rotation, inputMirrored, previewMirrored });
          expect(transformPoint(affine, x, point[1])).toEqual({ u, v });
        });
      }
    }
  }
  it('accounts for crop and letterbox in pixels, not the CSS preview', () => {
    const affine = cropToImage({ sourceWidth: 640, sourceHeight: 480, modelWidth: 400, modelHeight: 400,
      rotation: 0, crop: { x: 100, y: 50, width: 200, height: 100 },
      content: { x: 0, y: 100, width: 400, height: 200 } });
    expect(transformPoint(affine, 100, 150)).toEqual({ u: 150, v: 75 });
  });
  it('reverses letterboxed input mirror too', () => {
    const affine = cropToImage({ sourceWidth: 640, sourceHeight: 480, modelWidth: 400, modelHeight: 400,
      rotation: 0, inputMirrored: true, crop: { x: 100, y: 50, width: 200, height: 100 },
      content: { x: 0, y: 100, width: 400, height: 200 } });
    expect(transformPoint(affine, 300, 150)).toEqual({ u: 150, v: 75 });
  });
  it('rejects invalid geometry', () => {
    expect(() => cropToImage({ sourceWidth: 0, sourceHeight: 1, modelWidth: 1, modelHeight: 1, rotation: 0 })).toThrow();
  });
  it('normalizes screen angles', () => {
    expect(orientation(-90)).toBe(Orientation.ORIENTATION_270);
    expect(orientation(450)).toBe(Orientation.ORIENTATION_90);
  });
});
