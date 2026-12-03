import { spawnSync } from 'node:child_process';
import { resolve } from 'node:path';
const result = spawnSync(process.execPath, [
  'node_modules/@bufbuild/buf/bin/buf', 'generate', '../../crates/protocol/proto', '--template', 'buf.gen.yaml',
], { stdio: 'inherit', env: { ...process.env, BUF_CACHE_DIR: resolve('.cache/buf') } });
if (result.error) throw result.error;
process.exitCode = result.status ?? 1;
