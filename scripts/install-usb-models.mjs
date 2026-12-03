#!/usr/bin/env node
// Optional USB setup helper sharing the desktop background downloader's pinned artifacts.
import { createHash, randomBytes } from 'node:crypto';
import { readFile, writeFile, mkdir, rename, unlink, stat } from 'node:fs/promises';
import { resolve, join, dirname } from 'node:path';
import { pathToFileURL } from 'node:url';
import { inflateRawSync, crc32 } from 'node:zlib';
import pinnedArtifacts from '../models/artifacts.json' with { type: 'json' };

const MiB = 1024 * 1024;
const MAX_ARCHIVE = 256 * MiB;
const MAX_ENTRY = 160 * MiB;
const hash = bytes => createHash('sha256').update(bytes).digest('hex');

export const artifacts = pinnedArtifacts;

function safeName(name) {
  if (!name || /[\\:\x00-\x1f]/.test(name) || name.startsWith('/') ||
      name.replace(/\/$/, '').split('/').some(part => !part || part === '.' || part === '..')) {
    throw new Error('unsafe ZIP path');
  }
}

/** Read a bounded, single-disk ZIP directory; never use entry names as output paths. */
export function readZip(bytes) {
  if (!Buffer.isBuffer(bytes) || bytes.length < 22 || bytes.length > MAX_ARCHIVE) throw new Error('invalid ZIP size');
  let end = -1;
  for (let p = bytes.length - 22; p >= Math.max(0, bytes.length - 22 - 65535); p--) {
    if (bytes.readUInt32LE(p) === 0x06054b50 && p + 22 + bytes.readUInt16LE(p + 20) === bytes.length) { end = p; break; }
  }
  if (end < 0) throw new Error('ZIP directory not found');
  const count = bytes.readUInt16LE(end + 10);
  const length = bytes.readUInt32LE(end + 12);
  const start = bytes.readUInt32LE(end + 16);
  if (bytes.readUInt16LE(end + 4) || bytes.readUInt16LE(end + 6) ||
      bytes.readUInt16LE(end + 8) !== count || count === 65535 || count > 10000 ||
      start === 0xffffffff || length === 0xffffffff || start + length !== end) throw new Error('unsupported ZIP directory');
  const entries = new Map();
  let pos = start, total = 0;
  for (let i = 0; i < count; i++) {
    if (pos + 46 > end || bytes.readUInt32LE(pos) !== 0x02014b50) throw new Error('truncated ZIP directory');
    const flags = bytes.readUInt16LE(pos + 8), method = bytes.readUInt16LE(pos + 10);
    const crc = bytes.readUInt32LE(pos + 16), compressed = bytes.readUInt32LE(pos + 20), size = bytes.readUInt32LE(pos + 24);
    const nameLen = bytes.readUInt16LE(pos + 28), extraLen = bytes.readUInt16LE(pos + 30), commentLen = bytes.readUInt16LE(pos + 32);
    const offset = bytes.readUInt32LE(pos + 42);
    const next = pos + 46 + nameLen + extraLen + commentLen;
    if (next > end) throw new Error('truncated ZIP entry');
    const nameBytes = bytes.subarray(pos + 46, pos + 46 + nameLen);
    const name = new TextDecoder('utf-8', { fatal: true }).decode(nameBytes);
    safeName(name);
    const unixType = (bytes.readUInt32LE(pos + 38) >>> 16) & 0xf000;
    total += size;
    if (entries.has(name) || (flags & 0x2041) || ![0, 8].includes(method) ||
        bytes.readUInt16LE(pos + 34) || (unixType && ![0x8000, 0x4000].includes(unixType)) ||
        size > MAX_ENTRY || total > 1024 * MiB || (size && (!compressed || size > compressed * 1000)) ||
        offset + 30 > start || bytes.readUInt32LE(offset) !== 0x04034b50) throw new Error('unsafe ZIP entry');
    const localNameLen = bytes.readUInt16LE(offset + 26), localExtraLen = bytes.readUInt16LE(offset + 28);
    const data = offset + 30 + localNameLen + localExtraLen;
    if (data + compressed > start || bytes.readUInt16LE(offset + 6) !== flags || bytes.readUInt16LE(offset + 8) !== method ||
        !bytes.subarray(offset + 30, offset + 30 + localNameLen).equals(nameBytes) ||
        (!(flags & 8) && (bytes.readUInt32LE(offset + 14) !== crc || bytes.readUInt32LE(offset + 18) !== compressed || bytes.readUInt32LE(offset + 22) !== size))) throw new Error('ZIP local header mismatch');
    entries.set(name, { method, crc, compressed, size, data });
    pos = next;
  }
  if (pos !== end) throw new Error('ZIP directory length mismatch');
  return {
    extract(name) {
      const entry = entries.get(name);
      if (!entry || name.endsWith('/')) throw new Error('required ZIP entry missing');
      const packed = bytes.subarray(entry.data, entry.data + entry.compressed);
      const output = entry.method === 0 ? Buffer.from(packed) : inflateRawSync(packed, { maxOutputLength: Math.max(1, entry.size) });
      if (output.length !== entry.size || crc32(output) !== entry.crc) throw new Error('ZIP content integrity mismatch');
      return output;
    },
  };
}

async function matches(file, expected) {
  try {
    if ((await stat(file)).size > MAX_ENTRY) return false;
    return hash(await readFile(file)) === expected;
  }
  catch (error) { if (error.code === 'ENOENT') return false; throw error; }
}

async function atomicWrite(file, bytes) {
  await mkdir(dirname(file), { recursive: true });
  const temp = `${file}.${process.pid}.${randomBytes(6).toString('hex')}.tmp`;
  try { await writeFile(temp, bytes, { flag: 'wx' }); await rename(temp, file); }
  finally { await unlink(temp).catch(error => { if (error.code !== 'ENOENT') throw error; }); }
}

/** Follow only reviewed HTTPS URLs for this exact artifact; never let fetch follow redirects. */
export async function downloadArtifact(artifact, fetcher = fetch) {
  const allowed = new Set([artifact.url, ...artifact.redirect_urls]);
  const visited = new Set();
  const signal = AbortSignal.timeout(300000);
  let url = artifact.url;
  for (let redirects = 0; redirects <= 5; redirects++) {
    const parsed = new URL(url);
    if (parsed.protocol !== 'https:' || parsed.username || parsed.password || parsed.hash || !allowed.has(url)) {
      throw new Error(`unapproved download URL: ${artifact.file}`);
    }
    if (visited.has(url)) throw new Error(`download redirect loop: ${artifact.file}`);
    visited.add(url);
    const response = await fetcher(url, { redirect: 'manual', signal });
    if ([301, 302, 303, 307, 308].includes(response.status)) {
      await response.body?.cancel();
      const location = response.headers.get('location');
      if (!location) throw new Error(`download redirect missing location: ${artifact.file}`);
      url = new URL(location, url).href;
      continue;
    }
    if (!response.ok || !response.body) {
      await response.body?.cancel();
      throw new Error(`download failed: ${artifact.file}`);
    }
    const contentLength = response.headers.get('content-length');
    if (contentLength !== null && (!/^\d+$/.test(contentLength) || Number(contentLength) !== artifact.size)) {
      await response.body.cancel();
      throw new Error(`download size mismatch: ${artifact.file}`);
    }
    const chunks = [], digest = createHash('sha256');
    let size = 0;
    for await (const chunk of response.body) {
      size += chunk.length;
      if (size > artifact.size || size > MAX_ARCHIVE) throw new Error(`download too large: ${artifact.file}`);
      digest.update(chunk);
      chunks.push(chunk);
    }
    if (size !== artifact.size || digest.digest('hex') !== artifact.sha256) {
      throw new Error(`archive SHA-256/size mismatch: ${artifact.file}`);
    }
    return Buffer.concat(chunks, size);
  }
  throw new Error(`too many download redirects: ${artifact.file}`);
}

async function archive(artifact, from) {
  if (!from) return downloadArtifact(artifact);
  const file = join(from, artifact.file);
  if ((await stat(file)).size !== artifact.size) throw new Error(`archive size mismatch: ${artifact.file}`);
  const bytes = await readFile(file);
  if (hash(bytes) !== artifact.sha256) throw new Error(`archive SHA-256 mismatch: ${artifact.file}`);
  return bytes;
}

/** Install only pinned files. Offline mode never contacts a remote endpoint. */
export async function install({ dataDir, from }) {
  const manifests = new URL('../models/manifests/', import.meta.url);
  for (const [source, target] of [
    ['person-detector.yolox-tiny-humanart.json', 'person-detector.json'],
    ['wholebody.rtmw-dw-l-m.json', 'wholebody.json'],
    ['hand.rtmpose-m-hand5.json', 'hand.json'],
  ]) {
    const bytes = await readFile(new URL(source, manifests));
    const targetFile = join(dataDir, 'models', target);
    if (!(await matches(targetFile, hash(bytes)))) await atomicWrite(targetFile, bytes);
  }
  for (const artifact of artifacts) {
    const pending = [];
    for (const entry of artifact.entries) {
      if (!(await matches(join(dataDir, entry[1]), entry[2]))) pending.push(entry);
    }
    if (!pending.length) { console.log(`verified; skipping ${artifact.file}`); continue; }
    const zip = readZip(await archive(artifact, from));
    const extracted = pending.map(([name, destination, expected, expectedSize]) => {
      const bytes = zip.extract(name);
      if (bytes.length !== expectedSize || hash(bytes) !== expected) throw new Error(`extracted SHA-256 mismatch: ${destination}`);
      return [destination, bytes];
    });
    for (const [destination, bytes] of extracted) await atomicWrite(join(dataDir, destination), bytes);
    console.log(`installed ${artifact.file}`);
  }

}

export async function main(args = process.argv.slice(2)) {
  if (Number(process.versions.node.split('.')[0]) < 24) throw new Error('Node >=24 is required');
  let from;
  let dataDir = join(process.env.LOCALAPPDATA || 'data', 'tc-mocap');
  for (let i = 0; i < args.length; i++) {
    const arg = args[i];
    if (arg === '--accept-terms') continue; // Backward-compatible; acceptance is no longer required.
    else if (arg === '--data-dir' || arg === '--from') {
      const value = args[++i];
      if (!value || value.startsWith('--')) throw new Error(`missing value: ${arg}`);
      if (arg === '--data-dir') dataDir = value; else from = value;
    } else throw new Error(`unknown option: ${arg}`);
  }
  console.log('Pinned USB setup (Windows x64). Existing verified files are skipped.');
  for (const artifact of artifacts) console.log(`${artifact.url}\n  ${artifact.size} bytes; SHA-256 ${artifact.sha256}`);
  console.log('Runtime: ONNX Runtime MIT; DirectML redistributable terms. Model code/weights: Apache-2.0 per upstream repositories.');
  console.log('Training-data terms are UNVERIFIED and may include non-commercial/research restrictions. Weight redistribution is UNVERIFIED. Review upstream terms before use or distribution.');
  console.log(from ? 'Offline installation from supplied archives.' : 'Downloading only pinned HTTPS artifacts.');
  await install({ dataDir: resolve(dataDir), from: from && resolve(from) });
  console.log('USB runtime and models are installed and SHA-256 verified.');
}

if (process.argv[1] && import.meta.url === pathToFileURL(resolve(process.argv[1])).href) {
  main().catch(error => { console.error(error.message); process.exitCode = 1; });
}
