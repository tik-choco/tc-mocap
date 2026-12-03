// Build-time provisioning only. Runtime loads the same-origin static asset.
import { createHash } from 'node:crypto';
import { mkdir, readFile, writeFile } from 'node:fs/promises';

const SHA256 = 'fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1';
const SIZE = 7819105;
const SOURCE = 'https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task';
const args = process.argv.slice(2);
if (args.length && (args.length !== 2 || args[0] !== '--from')) throw new Error('usage: fetch-hand-model.mjs [--from model.task]');
let bytes;
if (args.length) bytes = await readFile(args[1]);
else {
  const response = await fetch(SOURCE, { redirect: 'error', credentials: 'omit', signal: AbortSignal.timeout(120_000) });
  if (!response.ok || !response.body) throw new Error('Model download failed');
  const reader = response.body.getReader();
  const chunks = [];
  let size = 0;
  try {
    for (;;) {
      const { done, value } = await reader.read();
      if (done) break;
      size += value.length;
      if (size > SIZE) throw new Error('Pinned model size exceeded');
      chunks.push(value);
    }
    bytes = Buffer.concat(chunks);
  } finally { await reader.cancel(); }
}
if (bytes.length !== SIZE || createHash('sha256').update(bytes).digest('hex') !== SHA256) throw new Error('Pinned model size/SHA-256 mismatch');
const directory = new URL('../public/models/', import.meta.url);
await mkdir(directory, { recursive: true });
await writeFile(new URL('hand_landmarker.task', directory), bytes);
console.log('Pinned local hand model verified and provisioned');
