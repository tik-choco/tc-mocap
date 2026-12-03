import { create } from '@bufbuild/protobuf';
import { expect, it, vi } from 'vitest';
import { BoardSpecSchema, CalibrationFeedbackSchema } from '../gen/mocap/v1/mocap_pb';
import { detect, type CharucoAbi, validateBoard } from './detector';
import { feedbackText } from './engine';
const board = create(BoardSpecSchema, { boardId: 'board', squaresX: 7, squaresY: 5, squareM: .04, markerM: .03, dictionary: 'DICT_4X4_50' });
it('copies ABI pixel-centre corners and always frees the exact RGBA allocation', () => {
  const memory = new WebAssembly.Memory({ initial: 1 });
  new Float32Array(memory.buffer, 100, 3).set([2, 1.25, 2.5]);
  const free = vi.fn();
  const abi: CharucoAbi = { memory, charuco_version: () => 1, charuco_alloc: () => 4, charuco_free: free,
    charuco_result_ptr: () => 100, charuco_detect_rgba: () => 1 };
  const corners = detect(abi, new Uint8ClampedArray(64), 4, 4, board);
  expect(corners).toEqual([{ id: 2, u: 1.25, v: 2.5 }]);
  expect(free).toHaveBeenCalledWith(4, 64);
  abi.charuco_detect_rgba = () => -4;
  expect(() => detect(abi, new Uint8ClampedArray(64), 4, 4, board)).toThrow();
  expect(free).toHaveBeenCalledTimes(2);
});
it('rejects unsupported boards and maps feedback to bounded Japanese guidance', () => {
  expect(() => validateBoard({ ...board, markerM: .05 })).toThrow();
  expect(feedbackText(create(CalibrationFeedbackSchema, { stage: 'intrinsics', coverage: .426, hint: 'TiltMore' }))).toContain('43% — ボードを少し傾けてください');
});
