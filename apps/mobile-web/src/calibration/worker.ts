import { installNetworkGuard } from '../privacy';
import { detect, type CharucoAbi } from './detector';
import type { BoardSpec } from '../gen/mocap/v1/mocap_pb';

installNetworkGuard();
let abi: CharucoAbi | undefined;
globalThis.onmessage = async (event: MessageEvent<{ type: string; url?: string; frame?: ImageBitmap; board?: BoardSpec }>) => {
  const { type, frame, board, url } = event.data;
  try {
    if (type === 'init' && url) {
      const response = await fetch(url, { redirect: 'error' });
      if (!response.ok) throw new Error('Detector missing');
      const { instance } = await WebAssembly.instantiate(await response.arrayBuffer(), {});
      abi = instance.exports as unknown as CharucoAbi;
      if (abi.charuco_version() !== 1) throw new Error('Unsupported ABI');
      globalThis.postMessage({ type: 'ready' });
    } else if (type === 'frame' && frame && board && abi) {
      const canvas = new OffscreenCanvas(frame.width, frame.height);
      const context = canvas.getContext('2d');
      if (!context) throw new Error('Canvas unavailable');
      context.drawImage(frame, 0, 0);
      const pixels = context.getImageData(0, 0, frame.width, frame.height);
      globalThis.postMessage({ type: 'result', corners: detect(abi, pixels.data, frame.width, frame.height, board) });
    } else throw new Error('Invalid worker state');
  } catch { globalThis.postMessage({ type: 'error' }); }
  finally { frame?.close(); }
};
