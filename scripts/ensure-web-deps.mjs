#!/usr/bin/env node
// Installs the PWA's npm dependencies from its lockfile when they are missing or older than
// the lockfile, so `just lint` / `just unit` work on a fresh checkout. Does nothing otherwise.
import { spawnSync } from 'node:child_process';
import { existsSync, statSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const root = resolve(fileURLToPath(new URL('..', import.meta.url)));
const app = join(root, 'apps', 'mobile-web');
const lockfile = join(app, 'package-lock.json');
const installed = join(app, 'node_modules', '.package-lock.json');

function upToDate() {
  if (!existsSync(installed)) return false;
  return statSync(installed).mtimeMs >= statSync(lockfile).mtimeMs;
}

if (upToDate()) process.exit(0);

console.log('Installing apps/mobile-web dependencies from package-lock.json');
const npm = process.platform === 'win32' ? 'npm.cmd' : 'npm';
const result = spawnSync(npm, ['ci', '--prefer-offline', '--no-audit', '--no-fund'], {
  cwd: app,
  stdio: 'inherit',
  shell: process.platform === 'win32',
});
if (result.error) {
  console.error(`Failed to run npm: ${result.error.message}`);
  process.exit(1);
}
process.exit(result.status ?? 1);
