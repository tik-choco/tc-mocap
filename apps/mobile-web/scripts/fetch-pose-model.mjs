// Build-time provisioning only. Runtime models are always served by the static site.
import { createHash } from 'node:crypto';
import { mkdir, readFile, writeFile } from 'node:fs/promises';

const SHA256 = '59929e1d1ee95287735ddd833b19cf4ac46d29bc7afddbbf6753c459690d574a';
const SOURCE = 'https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/1/pose_landmarker_lite.task';
const args = process.argv.slice(2);
if (args.length && (args.length !== 2 || args[0] !== '--from')) throw new Error('usage: fetch-pose-model.mjs [--from model.task]');
let bytes;
if (args.length) bytes = await readFile(args[1]);
else {
  const response = await fetch(SOURCE, { redirect: 'error', signal: AbortSignal.timeout(120_000) });
  if (!response.ok) throw new Error('Model download failed');
  bytes = new Uint8Array(await response.arrayBuffer());
}
if (createHash('sha256').update(bytes).digest('hex') !== SHA256) throw new Error('Pinned model SHA-256 mismatch');
const directory = new URL('../public/models/', import.meta.url);
await mkdir(directory, { recursive: true });
await writeFile(new URL('pose_landmarker_lite.task', directory), bytes);
console.log('Pinned local pose model verified and provisioned');
