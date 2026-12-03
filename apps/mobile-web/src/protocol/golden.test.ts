import { existsSync, readdirSync, readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { join } from 'node:path';
import { describe, expect, it } from 'vitest';
import { decode, encode } from './wire';

// Relative to apps/mobile-web; optional while the protocol worker is building.
const directory = fileURLToPath(new URL('../../../../crates/protocol/golden/', import.meta.url));
const files = existsSync(directory) ? readdirSync(directory).filter(name => name.endsWith('.bin')) : [];
function canonical(value: unknown): unknown {
  if (typeof value === 'bigint') return value.toString();
  if (Array.isArray(value)) return value.map(canonical);
  if (value && typeof value === 'object') {
    const result: Record<string, unknown> = {};
    for (const [key, field] of Object.entries(value)) {
      if (key === '$typeName' || field === undefined || field === null) continue;
      // Pre-detail goldens omit this additive repeated field; its wire default is [].
      if (key === 'details' && Array.isArray(field) && field.length === 0) continue;
      if (key === 'body') {
        const body = field as { case: string; value: unknown };
        result[body.case.replace(/[A-Z]/g, c => '_' + c.toLowerCase())] = canonical(body.value);
      } else { result[key.replace(/[A-Z]/g, c => '_' + c.toLowerCase())] = canonical(field); }
    }
    return result;
  }
  return value;
}
describe.skipIf(files.length === 0)('Rust protobuf golden interoperability', () => {
  for (const file of files) {
    it(file, () => {
      const bytes = new Uint8Array(readFileSync(join(directory, file)));
      const expected = JSON.parse(readFileSync(join(directory, file.replace(/\.bin$/, '.json')), 'utf8'));
      const message = decode(bytes);
      expect(canonical(message)).toEqual(canonical(expected));
      expect(encode(message)).toEqual(bytes);
    });
  }
});
