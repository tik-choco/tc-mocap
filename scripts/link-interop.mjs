// Offline Rust <-> actual PWA DeviceLink interop; no network or hardware involved.
import assert from 'node:assert/strict';
import { spawn, spawnSync } from 'node:child_process';
import { readFile, writeFile, mkdir } from 'node:fs/promises';
import { createRequire, stripTypeScriptTypes } from 'node:module';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const target = process.env.MOCAP_TARGET_DIR ? resolve(root, process.env.MOCAP_TARGET_DIR) : join(root, 'target', 'link-interop');
const compile = spawnSync('cargo', ['build', '-p', 'mocap-link', '--example', 'pc_stdio', '--offline', '--target-dir', target], { cwd: root, stdio: 'inherit' });
assert.equal(compile.status, 0, 'Rust harness build failed');
const moduleDir = join(target, 'interop-js');
await mkdir(moduleDir, { recursive: true });
for (const name of ['crypto', 'invite', 'records', 'index']) {
  const source = await readFile(join(root, 'apps', 'mobile-web', 'src', 'link', `${name}.ts`), 'utf8');
  const code = stripTypeScriptTypes(source, { mode: 'transform' }).replace(/(from\s+['"]\.\/[^'"]+)(['"])/g, '$1.mjs$2');
  await writeFile(join(moduleDir, `${name}.mjs`), code, 'utf8');
}
const { DeviceLink, parseInvite } = await import(pathToFileURL(join(moduleDir, 'index.mjs')).href);
// Resolve the app's installed runtime; never fetch a package or copy a codec.
const appRequire = createRequire(join(root, 'apps', 'mobile-web', 'package.json'));
for (const [sourcePath, name] of [
  ['gen/mocap/v1/mocap_pb.ts', 'mocap_pb'],
  ['protocol/wire.ts', 'wire'],
]) {
  const source = await readFile(join(root, 'apps', 'mobile-web', 'src', sourcePath), 'utf8');
  const code = stripTypeScriptTypes(source, { mode: 'transform' })
    .replace(/(from\s+)(['"])(@bufbuild\/protobuf(?:\/codegenv2)?)\2/g,
      (_, prefix, quote, specifier) => `${prefix}${quote}${pathToFileURL(appRequire.resolve(specifier)).href}${quote}`)
    .replace(/(['"])\.\.\/gen\/mocap\/v1\/mocap_pb\1/g, "'./mocap_pb.mjs'");
  await writeFile(join(moduleDir, `${name}.mjs`), code, 'utf8');
}
const { create } = await import(pathToFileURL(appRequire.resolve('@bufbuild/protobuf')).href);
const pb = await import(pathToFileURL(join(moduleDir, 'mocap_pb.mjs')).href);
const { decode, encode, envelope } = await import(pathToFileURL(join(moduleDir, 'wire.mjs')).href);
const child = spawn(join(target, 'debug', 'examples', process.platform === 'win32' ? 'pc_stdio.exe' : 'pc_stdio'), [], { cwd: root, stdio: ['pipe', 'pipe', 'inherit'] });
let buffer = Buffer.alloc(0);
const ready = [];
const waiting = [];
let failure;
function rejectAll(error) { failure = error; while (waiting.length) waiting.shift().reject(error); }
child.stdout.on('data', chunk => {
  buffer = Buffer.concat([buffer, chunk]);
  while (buffer.length >= 4 && buffer.length >= 4 + buffer.readUInt32BE(0)) {
    const length = buffer.readUInt32BE(0);
    assert(length <= 140_000, 'oversize harness response');
    const value = JSON.parse(buffer.subarray(4, 4 + length).toString('utf8'));
    buffer = buffer.subarray(4 + length);
    if (waiting.length) waiting.shift().resolve(value); else ready.push(value);
  }
});
child.on('error', rejectAll);
child.on('exit', code => rejectAll(new Error(`Rust harness exited (${code})`)));
function receive() {
  if (ready.length) return Promise.resolve(ready.shift());
  if (failure) return Promise.reject(failure);
  return new Promise((resolveResponse, reject) => {
    const timeout = setTimeout(() => reject(new Error('Rust harness timeout')), 15_000);
    waiting.push({ resolve: value => { clearTimeout(timeout); resolveResponse(value); }, reject: error => { clearTimeout(timeout); reject(error); } });
  });
}
async function command(value) {
  const body = Buffer.from(JSON.stringify(value));
  const header = Buffer.alloc(4); header.writeUInt32BE(body.length);
  child.stdin.write(Buffer.concat([header, body]));
  return (await receive()).actions;
}
const bytes = hex => Uint8Array.from(Buffer.from(hex, 'hex'));
const hex = value => Buffer.from(value).toString('hex');
const outgoing = actions => { const action = actions.find(a => a.type === 'Send'); assert(action, 'Send action'); return action; };
async function handshake(device, now, approve) {
  const ch = outgoing(await device.start(now));
  const sh = outgoing(await command({ op: 'handle', bytes: hex(ch.bytes), delivery: ch.delivery }));
  const cf = outgoing(await device.handle(bytes(sh.bytes), now));
  const pcActions = await command({ op: 'handle', bytes: hex(cf.bytes), delivery: cf.delivery });
  const finish = outgoing(pcActions);
  let deviceActions = await device.handle(bytes(finish.bytes), now);
  if (approve) {
    const pcPending = pcActions.find(a => a.type === 'PairingPending');
    const devicePending = deviceActions.find(a => a.type === 'PairingPending');
    assert(pcPending && devicePending); assert.equal(pcPending.sas, devicePending.sas);
    await assert.rejects(device.seal('reliable', new Uint8Array([1]), now));
    const accepted = outgoing(await command({ op: 'approve' }));
    deviceActions = await device.handle(bytes(accepted.bytes), now);
  }
  const accepted = deviceActions.find(a => a.type === 'Accepted'); assert(accepted, 'Accepted action');
  return accepted.resume;
}
async function data(device, now, delivery) {
  const c2s = new TextEncoder().encode(`synthetic ${delivery} device data`);
  const frame = await device.seal(delivery, c2s, now);
  assert.deepEqual(frame, c2s, 'v2 adds zero bytes to application frames');
  const received = await command({ op: 'handle', bytes: hex(frame), delivery });
  assert.equal(received.find(a => a.type === 'Deliver')?.plaintext, hex(c2s));
  const s2c = new TextEncoder().encode(`synthetic ${delivery} PC data`);
  const action = outgoing(await command({ op: 'seal', bytes: hex(s2c), delivery }));
  const actions = await device.handleOn(delivery, bytes(action.bytes), now);
  assert.equal(hex(actions.find(a => a.type === 'Deliver')?.plaintext ?? new Uint8Array()), hex(s2c));
}
let validatedMessages = 0;
let rejectedMessages = 0;
async function deviceMessage(device, now, body, valid = true) {
  const message = envelope(body);
  const plaintext = encode(message);
  const delivery = body.case === 'pose2dFrame' ? 'unreliable' : 'reliable';
  const frame = await device.seal(delivery, plaintext, now);
  assert.deepEqual(frame, plaintext, 'protobuf Envelope is unchanged on the data channel');
  // No receive delivery hint: production Mistlib has the same ABI.
  const actions = await command({ op: 'protocol', bytes: hex(frame) });
  if (valid) {
    const checked = actions.find(action => action.type === 'Validated');
    assert(checked, `Rust validated ${body.case}`);
    assert.equal(checked.kind, body.case);
    assert.deepEqual(decode(bytes(checked.canonical)), decode(plaintext), `Rust/TS fields: ${body.case}`);
    assert(!actions.some(action => action.type === 'ProtocolError'));
    ++validatedMessages;
  } else {
    assert(actions.some(action => action.type === 'ProtocolError'), `Rust rejected ${body.case}`);
    assert(!actions.some(action => action.type === 'Validated' || action.type === 'Send'));
    ++rejectedMessages;
  }
  return actions;
}
async function hostMessage(device, now, actions, expectedCase) {
  const sent = outgoing(actions);
  assert.equal(sent.delivery, 'reliable');
  const received = await device.handle(bytes(sent.bytes), now);
  const delivered = received.find(action => action.type === 'Deliver');
  assert(delivered, `PWA received ${expectedCase}`);
  const message = decode(delivered.plaintext);
  assert.equal(message.body.case, expectedCase);
  assert.deepEqual(decode(encode(message)), message);
  ++validatedMessages;
  return message.body.value;
}
async function protocolSession(device, now, deviceId, sessionId) {
  const body = (name, fields) => ({ case: name, value: create(
    name === 'pose2dFrame' ? pb.Pose2DFrameSchema : pb[`${name[0].toUpperCase()}${name.slice(1)}Schema`], fields) });
  const health = body('health', { captureFps: 30, inferenceFps: 24, queueDepth: 0,
    batteryLevel: 0, thermalThrottled: false, pageVisible: true, trackLive: true });
  await deviceMessage(device, now, health, false); // Hello is required even after link approval.
  const hello = { minProtocolVersion: 1, maxProtocolVersion: 1, deviceId, sessionId,
    mode: pb.ProcessingMode.KEYPOINTS_ONLY, appVersion: '0.1.0' };
  assert.notEqual(sessionId, deviceId, 'a session is not the authenticated device id');
  await deviceMessage(device, now, body('hello', { ...hello, deviceId: deviceId ^ 1n }), false);
  await deviceMessage(device, now, body('hello', hello));
  await deviceMessage(device, now, body('capabilities', { modelIds: ['mediapipe-pose-landmarker-lite'],
    webgpu: true, offscreenCanvas: true, requestVideoFrameCallback: true,
    captureTimeAvailable: true, maxCameras: 1 }));

  const request = await hostMessage(device, now, await command({ op: 'time_sync' }), 'timeSync');
  assert.equal(request.roundId, 7);
  assert.equal(request.hostSendNs, 9_007_199_254_740_997n);
  assert.equal(request.deviceClockId, 0n);
  const clockId = 18_446_744_073_709_551_615n;
  const timestamp = 9_007_199_254_740_995n;
  await deviceMessage(device, now, body('timeSync', { roundId: request.roundId,
    hostSendNs: request.hostSendNs, deviceClockId: clockId,
    deviceReceiveNs: timestamp, deviceSendNs: timestamp + 2n }));
  const camera = { cameraIndex: 0, cameraEpoch: 3, width: 1280, height: 720, fps: 30,
    orientation: pb.Orientation.ORIENTATION_0, previewMirrored: true, facing: 'user',
    exposureLocked: false, focusLocked: false, whiteBalanceLocked: false, intrinsicsRevision: 4 };
  await deviceMessage(device, now, body('cameraDescriptor', camera));
  const frame = { sessionId, cameraIndex: camera.cameraIndex, cameraEpoch: camera.cameraEpoch,
    sequence: 9_007_199_254_740_993n, modelId: 'mediapipe-pose-landmarker-lite',
    jointSchemaId: 'mocap-core-25', modelRevision: 'float16-1', personTrackId: 1,
    sourceClockId: clockId, frameTimestampNs: timestamp,
    timestampKind: pb.TimestampKind.PRESENTATION_ESTIMATE, timestampUncertaintyUs: 1000,
    inferenceEndNs: timestamp + 10_000_000n, imageWidth: camera.width, imageHeight: camera.height,
    orientation: camera.orientation, cropToImage: { a: 1, b: 0, tx: 0, c: 0, d: 1, ty: 0 },
    intrinsicsRevision: camera.intrinsicsRevision, joints: [
      { joint: 5, u: 640.5, v: 360.5, score: 0.75, visibility: 0 },
      { joint: 6, u: 641.5, v: 361.5, score: 0.875 },
    ], blur: 0, inferenceUs: 10_000, droppedFrames: 2 };
  await deviceMessage(device, now, body('pose2dFrame', frame));
  await deviceMessage(device, now, body('pose2dFrame', { ...frame, sessionId: sessionId ^ 1n }), false);
  await deviceMessage(device, now, body('pose2dFrame', { ...frame, cameraEpoch: 2 }), false);
  await deviceMessage(device, now, body('pose2dFrame', { ...frame,
    joints: [{ joint: 5, u: 640.5, v: 360.5, score: 2 }] }), false);
  await deviceMessage(device, now, health);

  const observation = { cameraIndex: camera.cameraIndex, cameraEpoch: camera.cameraEpoch,
    sequence: 9_007_199_254_740_994n, sourceClockId: clockId,
    frameTimestampNs: timestamp, boardId: 'default', corners: Array.from({ length: 8 }, (_, id) =>
      ({ id, u: 100.5 + id * 40, v: 200.5 + (id % 3) * 40 })) };
  await deviceMessage(device, now, body('calibrationObservation', observation), false);
  const control = await hostMessage(device, now, await command({ op: 'calibrate' }), 'calibrationControl');
  assert.equal(control.enabled, true);
  assert.equal(control.cameraIndex, camera.cameraIndex);
  assert.equal(control.cameraEpoch, camera.cameraEpoch);
  assert.equal(control.maxRateHz, 5);
  assert.equal(control.board.boardId, observation.boardId);
  assert.equal(control.board.squaresX, 7); assert.equal(control.board.squaresY, 5);
  assert.equal(control.board.squareM, Math.fround(0.04));
  assert.equal(control.board.markerM, Math.fround(0.03));
  assert.equal(control.board.dictionary, 'DICT_4X4_50');
  const response = await deviceMessage(device, now, body('calibrationObservation', observation));
  const feedback = await hostMessage(device, now, response, 'calibrationFeedback');
  assert.equal(feedback.cameraIndex, camera.cameraIndex);
  assert.equal(feedback.stage, 'intrinsics'); assert.equal(feedback.hint, 'TiltMore');
  assert.equal(feedback.coverage, 0.5); assert.equal(feedback.fitViews, 1);
  assert.equal(feedback.validationViews, 0); assert.equal(feedback.lastCorners, observation.corners.length);
  await deviceMessage(device, now, body('calibrationObservation', { ...observation, boardId: 'other' }), false);
  await deviceMessage(device, now, body('calibrationObservation', { ...observation,
    corners: [observation.corners[0], observation.corners[0]] }), false);
  const stopped = await hostMessage(device, now, await command({ op: 'stop_calibration' }), 'calibrationControl');
  assert.equal(stopped.enabled, false); assert.equal(stopped.board, undefined); assert.equal(stopped.maxRateHz, 0);
  await deviceMessage(device, now, body('calibrationObservation', observation), false);
  const goodbye = await hostMessage(device, now, await command({ op: 'goodbye' }), 'goodbye');
  assert.equal(goodbye.reason, 'normal');
  await deviceMessage(device, now, body('goodbye', { reason: 'normal' }));
}
try {
  const { inviteUrl, now } = await receive();
  const identity = await crypto.subtle.generateKey({ name: 'ECDSA', namedCurve: 'P-256' }, false, ['sign', 'verify']);
  const device = await DeviceLink.pair(identity, await parseInvite(inviteUrl, now), 'device-example', 'phone-a');
  const resume = await handshake(device, now, true);
  await data(device, now, 'reliable'); await data(device, now, 'unreliable');
  await protocolSession(device, now, BigInt(resume.deviceId), 18_446_744_073_709_551_613n);
  const close = outgoing(await command({ op: 'close' }));
  assert((await device.handle(bytes(close.bytes), now)).some(a => a.type === 'Closed' && a.reason === 'normal'));
  await command({ op: 'resume' });
  const resumed = await DeviceLink.resume(identity, resume, 'device-example', 'phone-a');
  await handshake(resumed, now, false);
  await data(resumed, now, 'reliable'); await data(resumed, now, 'unreliable');
  await protocolSession(resumed, now, BigInt(resume.deviceId), 18_446_744_073_709_551_611n);
  const resumedClose = outgoing(await command({ op: 'close' }));
  await resumed.handle(bytes(resumedClose.bytes), now);
  const anotherInvite = (await command({ op: 'invite' })).find(a => a.type === 'Invite');
  assert(anotherInvite);
  const otherIdentity = await crypto.subtle.generateKey({ name: 'ECDSA', namedCurve: 'P-256' }, false, ['sign', 'verify']);
  const other = await DeviceLink.pair(otherIdentity, await parseInvite(anotherInvite.url, now), 'device-example', 'phone-b');
  const otherResume = await handshake(other, now, true);
  assert.notEqual(otherResume.deviceId, resume.deviceId);
  await command({ op: 'close' });
  await command({ op: 'resume' });
  const survivor = await DeviceLink.resume(identity, resume, 'device-example', 'phone-a');
  await handshake(survivor, now, false);
  const rotation = outgoing(await command({ op: 'revoke_rotate', bytes: otherResume.deviceId }));
  const updated = (await survivor.handle(bytes(rotation.bytes), now)).find(a => a.type === 'SignalingSecretRotated');
  assert(updated, 'remaining approved peer receives signed secret rotation');
  assert.notEqual(updated.resume.signalingSecret, resume.signalingSecret);
  assert.notEqual(updated.resume.room, resume.room);
  assert.equal(updated.resume.pcPublicKey, resume.pcPublicKey, 'rotation preserves the PC pin');
  await command({ op: 'resume' });
  const rotated = await DeviceLink.resume(identity, updated.resume, 'device-example', 'phone-a');
  await handshake(rotated, now, false);
  await data(rotated, now, 'reliable'); await data(rotated, now, 'unreliable');
  await command({ op: 'close' });
  await command({ op: 'resume' });
  const revoked = await DeviceLink.resume(otherIdentity, otherResume, 'device-example', 'phone-b');
  const revokedHello = outgoing(await revoked.start(now));
  const denied = await command({ op: 'handle', bytes: hex(revokedHello.bytes), delivery: 'reliable' });
  assert(denied.some(a => a.type === 'Closed'), 'revoked identity cannot resume');
  assert(!denied.some(a => a.type === 'Accepted' || a.type === 'Deliver'));
  console.log('link v2 interop: pair, matching SAS, approve, both channels/both directions, signed close, resume, revoke+rotate, new-secret resume PASS');
  assert.equal(validatedMessages, 26);
  assert.equal(rejectedMessages, 18);
  console.log(`protobuf interop: ${validatedMessages} validated messages, ${rejectedMessages} invalid messages rejected; Hello/Capabilities, TimeSync, CameraDescriptor, Pose2DFrame, Health, Goodbye, calibration start/observation/feedback/stop, new resume session PASS`);
} finally {
  child.stdin.end();
  child.kill();
}
