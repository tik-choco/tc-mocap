import type { BoardSpec } from '../gen/mocap/v1/mocap_pb';

/** Raw ABI v1 exports. Results use source pixel centres without a half-pixel shift. */
export interface CharucoAbi {
  memory: WebAssembly.Memory;
  charuco_version(): number;
  charuco_alloc(length: number): number;
  charuco_free(pointer: number, length: number): void;
  charuco_detect_rgba(pointer: number, width: number, height: number, x: number, y: number, square: number, marker: number): number;
  charuco_result_ptr(): number;
}

export function validateBoard(board: BoardSpec): void {
  if (board.dictionary !== 'DICT_4X4_50' || !/^[A-Za-z0-9_.-]{1,128}$/.test(board.boardId) ||
      !Number.isInteger(board.squaresX) || !Number.isInteger(board.squaresY) ||
      board.squaresX < 3 || board.squaresY < 3 || board.squaresX * board.squaresY > 100 ||
      !Number.isFinite(board.squareM) || !Number.isFinite(board.markerM) ||
      board.markerM <= 0 || board.markerM >= board.squareM) throw new Error('Invalid board');
}

/** Copy corners before releasing the input; bounded-search failure discards output. */
export function detect(abi: CharucoAbi, rgba: Uint8ClampedArray, width: number, height: number, board: BoardSpec): { id: number; u: number; v: number }[] {
  validateBoard(board);
  if (abi.charuco_version() !== 1 || rgba.length !== width * height * 4) throw new Error('Invalid detector ABI/input');
  const pointer = abi.charuco_alloc(rgba.length);
  if (!pointer) throw new Error('Detector allocation failed');
  try {
    new Uint8Array(abi.memory.buffer, pointer, rgba.length).set(rgba);
    const count = abi.charuco_detect_rgba(pointer, width, height, board.squaresX, board.squaresY, board.squareM, board.markerM);
    if (count < 0 || count > (board.squaresX - 1) * (board.squaresY - 1)) throw new Error('Detector failed');
    const values = count ? new Float32Array(abi.memory.buffer, abi.charuco_result_ptr(), count * 3).slice() : [];
    const corners = [];
    let previous = -1;
    for (let i = 0; i < count; ++i) {
      const [id, u, v] = [values[i * 3], values[i * 3 + 1], values[i * 3 + 2]];
      if (!Number.isInteger(id) || id <= previous || id >= (board.squaresX - 1) * (board.squaresY - 1) ||
          !Number.isFinite(u) || !Number.isFinite(v) || u < 0 || v < 0 || u >= width || v >= height) throw new Error('Invalid corners');
      corners.push({ id, u, v }); previous = id;
    }
    return corners;
  } finally { abi.charuco_free(pointer, rgba.length); }
}
