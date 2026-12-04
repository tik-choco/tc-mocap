import { defineConfig } from 'vite';
import { cpSync, existsSync, readFileSync, readdirSync, writeFileSync } from 'node:fs';
import { createHash } from 'node:crypto';

// @mediapipe/tasks-vision ships a usage-logging client that POSTs performance stats to a
// remote endpoint every 60 s. Product invariant: no analytics / external requests at all.
// Neutralise it at build time (exact version pinned; fail the build if the code shape changes).
const MEDIAPIPE_LOG_URL = '"https://odml.pa.googleapis.com/v1/log"'; // privacy-audit: allow (string being removed)
const MEDIAPIPE_FLUSH = 'flush(t,e){if(this.error)';
const disableMediaPipeTelemetry = {
  name: 'disable-mediapipe-telemetry',
  enforce: 'pre',
  transform(code, id) {
    if (!id.includes('@mediapipe/tasks-vision') || !code.includes('odml')) return null;
    if (!code.includes(MEDIAPIPE_LOG_URL) || !code.includes(MEDIAPIPE_FLUSH)) {
      throw new Error('MediaPipe telemetry code changed; review and update disable-mediapipe-telemetry');
    }
    return code
      .replace(MEDIAPIPE_FLUSH, 'flush(t,e){this.i=[];t?.();return;if(this.error)')
      .replace(MEDIAPIPE_LOG_URL, '"about:invalid#telemetry-disabled"');
  },
};

export default defineConfig(({ command }) => ({
  base: './',
  worker: { format: 'es', plugins: () => [disableMediaPipeTelemetry] },
  plugins: [disableMediaPipeTelemetry, {
    name: 'local-vision-wasm',
    closeBundle() {
      if (command !== 'build') return;
      cpSync('node_modules/@mediapipe/tasks-vision/wasm', 'dist/wasm', { recursive: true });
      const paths = ['./manifest.webmanifest', './icon.svg', './charuco.wasm', './desktop-setup.html', ...['assets', 'wasm', 'models'].flatMap(directory =>
        readdirSync(`dist/${directory}`).map(name => `./${directory}/${name}`))];
      const hash = createHash('sha256').update(readFileSync('dist/index.html'));
      paths.forEach(path => hash.update(readFileSync(`dist/${path}`)));
      const revision = hash.digest('hex').slice(0, 16);
      const sw = readFileSync('public/sw.js', 'utf8')
        .replace("'tc-mocap-static-v1'", JSON.stringify(`tc-mocap-static-${revision}`))
        .replace("['./', './manifest.webmanifest', './icon.svg']", JSON.stringify(['./', ...paths]));
      writeFileSync('dist/sw.js', sw);
      if (!existsSync('public/models/pose_landmarker_lite.task') ||
          createHash('sha256').update(readFileSync('public/models/pose_landmarker_lite.task')).digest('hex') !==
          '59929e1d1ee95287735ddd833b19cf4ac46d29bc7afddbbf6753c459690d574a') {
        throw new Error('Provision the hash-verified pinned local pose model before building.');
      }
      if (!existsSync('public/models/hand_landmarker.task') ||
          readFileSync('public/models/hand_landmarker.task').length !== 7819105 ||
          createHash('sha256').update(readFileSync('public/models/hand_landmarker.task')).digest('hex') !==
          'fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1') {
        throw new Error('Provision the hash-verified pinned local hand model before building.');
      }
    },
    configureServer(server) {
      server.middlewares.use('/wasm', (req, res, next) => {
        import('node:fs').then(({ createReadStream }) => {
          const name = (req.url ?? '').split('?')[0].replace(/^\//, '');
          if (!/^[a-z_]+\.(wasm|js)$/.test(name)) return next();
          const path = `node_modules/@mediapipe/tasks-vision/wasm/${name}`;
          if (!existsSync(path)) return next();
          res.setHeader('Content-Type', name.endsWith('.wasm') ? 'application/wasm' : 'text/javascript');
          createReadStream(path).pipe(res);
        }).catch(next);
      });
    },
  }],
}));
