// Build locally, offline; the copied public asset is generated, not source.
import { spawnSync } from 'node:child_process';
import { copyFileSync, mkdirSync, statSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { join } from 'node:path';

const root = fileURLToPath(new URL('../../../', import.meta.url));
const flags = process.env.CARGO_ENCODED_RUSTFLAGS
  || (process.env.RUSTFLAGS || '').trim().split(/\s+/).filter(Boolean).join('\x1f');
const targetDir = process.env.CARGO_TARGET_DIR || 'target/charuco-wasm';
const result = spawnSync(process.env.CARGO || 'cargo', [
  'build', '-p', 'mocap-charuco', '--release', '--target', 'wasm32-unknown-unknown',
  '--offline', '--target-dir', targetDir,
], {
  cwd: root,
  stdio: 'inherit',
  env: {
    ...process.env,
    CARGO_PROFILE_RELEASE_DEBUG: '0',
    CARGO_ENCODED_RUSTFLAGS: [flags, `--remap-path-prefix=${root}=.`].filter(Boolean).join('\x1f'),
  },
});
if (result.error || result.status !== 0) {
  throw new Error('Offline ChArUco wasm build failed');
}
const source = join(root, targetDir, 'wasm32-unknown-unknown/release/mocap_charuco.wasm');
const output = join(root, 'apps/mobile-web/public/charuco.wasm');
mkdirSync(join(root, 'apps/mobile-web/public'), { recursive: true });
copyFileSync(source, output);
console.log(`Built charuco.wasm (${statSync(output).size} bytes)`);
