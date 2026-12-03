// Deterministic plain-WebAssembly ABI check, using only synthetic local images.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { join } from 'node:path';

const root = fileURLToPath(new URL('../../../', import.meta.url));
const bytes = readFileSync(join(root, 'apps/mobile-web/public/charuco.wasm'));
assert.ok(!bytes.includes(Buffer.from(root)), 'Build must remap local source paths');
const module = await WebAssembly.compile(bytes);
assert.deepEqual(WebAssembly.Module.imports(module), []);
const e = (await WebAssembly.instantiate(module, {})).exports;
assert.equal(e.charuco_version(), 1);
assert.equal(e.charuco_alloc(0), 0);
assert.equal(e.charuco_alloc(0xffffffff), 0);
assert.equal(e.charuco_detect_rgba(1234, 640, 480, 7, 5, .04, .03), -1);
assert.equal(e.charuco_result_ptr(), 0);

for (const name of ['front', 'perspective', 'noise', 'edge']) {
  const fixture = join(root, 'crates/charuco/tests/fixtures', name);
  const pgm = readFileSync(`${fixture}.pgm`);
  assert.equal(pgm.subarray(0, 15).toString(), 'P5\n640 480\n255\n');
  const reference = JSON.parse(readFileSync(`${fixture}.json`, 'utf8'));
  const len = 640 * 480 * 4;
  const ptr = e.charuco_alloc(len);
  assert.ok(ptr);
  const rgba = new Uint8Array(e.memory.buffer, ptr, len);
  for (let i = 0; i < 640 * 480; i++) {
    rgba[i * 4] = rgba[i * 4 + 1] = rgba[i * 4 + 2] = pgm[15 + i];
    rgba[i * 4 + 3] = 255;
  }
  const count = e.charuco_detect_rgba(ptr, 640, 480, 7, 5, .04, .03);
  assert.equal(count, reference.corners.length);
  const output = new Float32Array(e.memory.buffer, e.charuco_result_ptr(), count * 3).slice();
  const errors = [];
  for (let i = 0; i < count; i++) {
    const [id, u, v] = output.subarray(i * 3, i * 3 + 3);
    const expected = reference.corners.find(c => c[0] === id);
    assert.ok(expected);
    errors.push(Math.hypot(u - expected[1], v - expected[2]));
  }
  errors.sort((a,b) => a-b);
  assert.ok(errors[Math.floor(count / 2)] <= .15);
  assert.ok(errors.at(-1) <= .5);
  assert.equal(e.charuco_detect_rgba(ptr, 640, 480, 1, 5, .04, .03), -2);
  assert.equal(e.charuco_result_ptr(), 0);
  assert.equal(e.charuco_detect_rgba(ptr + 1, 640, 480, 7, 5, .04, .03), -1);
  e.charuco_free(ptr, len + 1); // mismatched length leaves original allocation valid
  assert.equal(e.charuco_detect_rgba(ptr, 640, 480, 7, 5, .04, .03), count);
  e.charuco_free(ptr, len);
  e.charuco_free(ptr, len); // double free is harmless
  assert.equal(e.charuco_detect_rgba(ptr, 640, 480, 7, 5, .04, .03), -1);
  console.log(`${name}: wasm ${count} corners, max ${errors.at(-1).toFixed(6)} px`);
}
console.log(`Plain WebAssembly ABI verified (${bytes.length} bytes)`);
