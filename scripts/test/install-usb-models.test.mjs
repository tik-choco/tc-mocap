import test from 'node:test';
import assert from 'node:assert/strict';
import { deflateRawSync, crc32 } from 'node:zlib';
import { createHash } from 'node:crypto';
import { mkdtemp, rm, readFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { readZip, main, downloadArtifact, artifacts } from '../install-usb-models.mjs';

function fixture({ name = 'models/test.onnx', method = 8, flags = 0, data = Buffer.from('synthetic model'), size, mode = 0 } = {}) {
  const filename = Buffer.from(name);
  const packed = method === 0 ? data : deflateRawSync(data);
  const local = Buffer.alloc(30), central = Buffer.alloc(46), end = Buffer.alloc(22);
  local.writeUInt32LE(0x04034b50); local.writeUInt16LE(20, 4); local.writeUInt16LE(flags, 6); local.writeUInt16LE(method, 8);
  local.writeUInt32LE(crc32(data), 14); local.writeUInt32LE(packed.length, 18); local.writeUInt32LE(size ?? data.length, 22); local.writeUInt16LE(filename.length, 26);
  central.writeUInt32LE(0x02014b50); central.writeUInt16LE(20, 6); central.writeUInt16LE(flags, 8); central.writeUInt16LE(method, 10);
  central.writeUInt32LE(crc32(data), 16); central.writeUInt32LE(packed.length, 20); central.writeUInt32LE(size ?? data.length, 24); central.writeUInt16LE(filename.length, 28); central.writeUInt32LE(mode, 38);
  end.writeUInt32LE(0x06054b50); end.writeUInt16LE(1, 8); end.writeUInt16LE(1, 10); end.writeUInt32LE(central.length + filename.length, 12); end.writeUInt32LE(local.length + filename.length + packed.length, 16);
  return Buffer.concat([local, filename, packed, central, filename, end]);
}

test('extracts only requested stored/deflated files and checks CRC', () => {
  for (const method of [0, 8]) {
    const bytes = fixture({ method });
    const zip = readZip(bytes);
    assert.equal(zip.extract('models/test.onnx').toString(), 'synthetic model');
    assert.throws(() => zip.extract('missing'), /missing/);
    const changed = Buffer.from(bytes);
    changed[30 + Buffer.byteLength('models/test.onnx')] ^= 1;
    assert.throws(() => readZip(changed).extract('models/test.onnx'));
  }
});

test('rejects zip-slip paths, encryption, links and expansion bombs', () => {
  for (const name of ['../x', '/x', 'a/../x', 'a\\x', 'C:/x', 'a\0x', 'a//x']) assert.throws(() => readZip(fixture({ name })), /unsafe ZIP path/);
  assert.throws(() => readZip(fixture({ flags: 1 })), /unsafe ZIP entry/);
  assert.throws(() => readZip(fixture({ mode: 0xa0000000 })), /unsafe ZIP entry/);
  assert.throws(() => readZip(fixture({ size: 161 * 1024 * 1024 })), /unsafe ZIP entry/);
  assert.throws(() => readZip(fixture({ size: 1024 * 1024 })), /unsafe ZIP entry/);
  assert.throws(() => readZip(fixture({ method: 12 })), /unsafe ZIP entry/);
});

test('rejects truncated, inconsistent, multi-disk and ZIP64 directories', () => {
  const bytes = fixture();
  assert.throws(() => readZip(bytes.subarray(0, bytes.length - 1)));
  for (const [offset, value, width] of [[4, 1, 2], [10, 65535, 2], [16, 0xffffffff, 4], [12, 1, 4]]) {
    const changed = Buffer.from(bytes);
    if (width === 2) changed.writeUInt16LE(value, changed.length - 22 + offset);
    else changed.writeUInt32LE(value, changed.length - 22 + offset);
    assert.throws(() => readZip(changed));
  }
  const changed = Buffer.from(bytes);
  changed.writeUInt16LE(1, 6);
  assert.throws(() => readZip(changed), /header mismatch/);
});

test('offline setup needs no acceptance and accepts the legacy flag without networking', async () => {
  const dir = await mkdtemp(join(tmpdir(), 'mocap-installer-'));
  const originalFetch = globalThis.fetch;
  globalThis.fetch = () => { throw new Error('network forbidden'); };
  try {
    for (const flags of [[], ['--accept-terms']]) {
      await assert.rejects(main(['--from', join(dir, 'missing-archives'), '--data-dir', dir, ...flags]), { code: 'ENOENT' });
    }
  } finally {
    globalThis.fetch = originalFetch;
    await rm(dir, { recursive: true, force: true });
  }
  await assert.rejects(main(['--data-dir']), /missing value/);
  await assert.rejects(main(['--unknown']), /unknown option/);
});

const payload = Buffer.from('synthetic archive');
const artifact = {
  file: 'test.zip', url: 'https://example.com/pinned.zip',
  redirect_urls: ['https://example.org/pinned.zip'], size: payload.length,
  sha256: createHash('sha256').update(payload).digest('hex'),
};

test('downloads with manual pinned HTTPS redirects and bounded hash verification', async () => {
  const calls = [];
  const bytes = await downloadArtifact(artifact, async (url, options) => {
    calls.push(url);
    assert.equal(options.redirect, 'manual');
    assert.ok(options.signal instanceof AbortSignal);
    return calls.length === 1
      ? new Response(null, { status: 302, headers: { location: artifact.redirect_urls[0] } })
      : new Response(payload, { headers: { 'content-length': String(payload.length) } });
  });
  assert.deepEqual(bytes, payload);
  assert.deepEqual(calls, [artifact.url, artifact.redirect_urls[0]]);
});

test('refuses HTTP, different hosts, different files, credentials and redirect loops', async () => {
  for (const location of ['http://example.org/pinned.zip', 'https://example.net/pinned.zip',
    'https://example.org/other.zip', 'https://user:pass@example.org/pinned.zip',
    'https://example.org/pinned.zip#fragment', artifact.url]) {
    let calls = 0;
    await assert.rejects(downloadArtifact(artifact, async () => {
      calls++;
      return new Response(null, { status: 302, headers: { location } });
    }), /unapproved|loop/);
    assert.equal(calls, 1, 'unsafe redirect must never be fetched');
  }
  await assert.rejects(downloadArtifact({ ...artifact, url: 'http://example.com/pinned.zip' }, () => {
    throw new Error('must never fetch');
  }), /unapproved/);
  await assert.rejects(downloadArtifact(artifact, async () => new Response(null, { status: 302 })), /missing location/);
});

test('rejects overflowing, truncated, corrupt and interrupted responses', async () => {
  for (const bytes of [Buffer.concat([payload, Buffer.from('x')]), payload.subarray(1), Buffer.alloc(payload.length)]) {
    await assert.rejects(downloadArtifact(artifact, async () => new Response(bytes)), /too large|SHA-256\/size/);
  }
  await assert.rejects(downloadArtifact(artifact, async () => new Response(payload, {
    headers: { 'content-length': String(payload.length + 1) },
  })), /size mismatch/);
  await assert.rejects(downloadArtifact(artifact, async () => new Response(new ReadableStream({
    start(controller) { controller.enqueue(payload.subarray(0, 1)); controller.error(new Error('interrupted')); },
  }))), /interrupted/);
  assert.deepEqual(await downloadArtifact(artifact, async () => new Response(payload)), payload);
});

test('shared artifact entries have pinned extracted sizes and per-artifact HTTPS redirects', () => {
  assert.deepEqual(artifacts.flatMap(item => item.entries.map(entry => entry[3])),
    [17270304, 22048, 18527776, 20283006, 128976616, 55080248]);
  for (const item of artifacts) {
    assert.match(item.sha256, /^[a-f0-9]{64}$/);
    for (const url of [item.url, ...item.redirect_urls]) assert.equal(new URL(url).protocol, 'https:');
    for (const [, destination, sha256, size] of item.entries) {
      assert.match(destination, /^(runtime|models)\/[a-zA-Z0-9_.-]+$/);
      assert.match(sha256, /^[a-f0-9]{64}$/);
      assert.ok(size > 0 && size < 160 * 1024 * 1024);
    }
  }
});

test('dedicated hand asset matches its manifest and real static spatial shape', async () => {
  const manifest = JSON.parse(await readFile(new URL('../../models/manifests/hand.rtmpose-m-hand5.json', import.meta.url), 'utf8'));
  const artifact = artifacts.find(item => item.entries.some(entry => entry[1] === 'models/hand.onnx'));
  assert.equal(artifact.size, 51270352);
  assert.equal(artifact.sha256, '45c9e1aa21b8fe33859973c49bce4647645d312e7a226e398a42f9137d44a56d');
  assert.deepEqual(artifact.redirect_urls, []);
  assert.equal(artifact.entries[0][2], manifest.sha256);
  assert.equal(artifact.entries[0][3], 55080248);
  assert.deepEqual(manifest.input.shape, [1, 3, 256, 256]);
  assert.deepEqual(manifest.joint_mapping, []);
  assert.deepEqual(manifest.detail_mapping, Array.from({ length: 21 }, (_, i) => ({ model_index: i, detail_id: i })));
});
