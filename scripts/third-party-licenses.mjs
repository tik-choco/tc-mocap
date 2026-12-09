#!/usr/bin/env node
// Writes the license texts of everything linked into the Windows desktop package.
// Usage: node scripts/third-party-licenses.mjs <output-file>
import { execFileSync } from 'node:child_process';
import { existsSync, readFileSync, readdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const root = resolve(fileURLToPath(new URL('..', import.meta.url)));
const output = process.argv[2];
if (!output) throw new Error('usage: third-party-licenses.mjs <output-file>');

const metadata = JSON.parse(execFileSync('cargo', ['metadata', '--locked', '--format-version', '1',
  '--filter-platform', 'x86_64-pc-windows-msvc'], { cwd: root, encoding: 'utf8', maxBuffer: 256 * 1024 * 1024 }));
const packages = new Map(metadata.packages.map((p) => [p.id, p]));
const nodes = new Map(metadata.resolve.nodes.map((n) => [n.id, n]));

// Follow normal dependencies only; build and dev dependencies are not shipped.
const queue = metadata.packages
  .filter((p) => !p.source && ['mocap-desktop', 'mocap-steamvr-driver'].includes(p.name)).map((p) => p.id);
if (queue.length !== 2) throw new Error('desktop or SteamVR driver package not found');
const shipped = new Set(queue);
for (const id of queue) {
  for (const dep of nodes.get(id).deps) {
    if (shipped.has(dep.pkg) || !dep.dep_kinds.some((k) => k.kind === null)) continue;
    shipped.add(dep.pkg);
    queue.push(dep.pkg);
  }
}
const thirdParty = [...shipped].map((id) => packages.get(id)).filter((p) => p.source)
  .sort((a, b) => a.name.localeCompare(b.name, 'en') || a.version.localeCompare(b.version, 'en'));

const LICENSE_FILE = /^(licen[cs]e|copying|copyright|notice|unlicense)([-_.]|$)/i;
// Nested files cover vendored sources such as C libraries.
const licenseFiles = (dir) => readdirSync(dir, { withFileTypes: true }).flatMap((entry) => {
  const path = join(dir, entry.name);
  if (entry.isFile() && LICENSE_FILE.test(entry.name) && !/\.rs$/.test(entry.name)) return [path];
  return entry.isDirectory() && entry.name !== '.git' ? licenseFiles(path) : [];
});
const read = (path) => readFileSync(path, 'utf8').replaceAll('\r\n', '\n').trim();
// Git dependencies may keep their license only at the repository root.
const repositoryLicense = (pkg) => {
  if (!pkg.source.startsWith('git+')) return [];
  for (let dir = dirname(dirname(pkg.manifest_path)); dir !== dirname(dir); dir = dirname(dir)) {
    const path = join(dir, 'LICENSE');
    if (existsSync(path)) return [path];
    if (existsSync(join(dir, '.git'))) break;
  }
  return [];
};

const texts = new Map(); // license text -> packages using it
const add = (text, user) => texts.set(text, [...(texts.get(text) ?? []), user]);
const missing = [];
for (const pkg of thirdParty) {
  const user = `${pkg.name} ${pkg.version}`;
  let files = licenseFiles(dirname(pkg.manifest_path));
  if (!files.length) files = repositoryLicense(pkg);
  if (files.length) for (const text of new Set(files.map(read))) add(text, user);
  else missing.push([pkg, user]);
}
// Some crates omit the text. The Apache-2.0 text is generic, so another package's copy applies.
const apache = [...texts.keys()].find((t) => /^Apache License\s+Version 2\.0/.test(t) && t.includes('END OF TERMS AND CONDITIONS'));
for (const [pkg, user] of missing) {
  if (!apache || !/\bApache-2\.0\b/.test(pkg.license ?? '') || / AND /.test(pkg.license)) {
    throw new Error(`no license text found for ${user} (${pkg.license})`);
  }
  add(apache, user);
}
add(read(join(root, 'crates/steamvr-driver/vendor/openvr/LICENSE')), 'OpenVR driver header');
add(read(join(root, 'tools/ui-vendor/THIRD_PARTY_LICENSES.txt')), 'Administration UI (three, @pixiv/three-vrm)');

const sourceUrl = (p) => p.source.startsWith('git+') ? p.source.slice(4) : `https://crates.io/crates/${p.name}/${p.version}`; // privacy-audit: allow
const rule = '='.repeat(78);
writeFileSync(output, [
  'Third-party software in the tc-mocap desktop app',
  'The source code of each Rust package is available from the URL in this list.',
  thirdParty.map((p) => `- ${p.name} ${p.version} (${p.license}): ${sourceUrl(p)}`).join('\n'),
  ...[...texts].map(([text, users]) => `${rule}\nUsed by: ${users.join(', ')}\n${rule}\n\n${text}`),
].join('\n\n') + '\n');
console.log(`third-party-licenses: ${thirdParty.length} packages, ${texts.size} license texts`);
