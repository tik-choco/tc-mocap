import * as Retarget from "./retarget.js";
import { BONES } from "./view3d.js";

export const AVATAR_LIMIT = 128 * 1024 * 1024;
const { RETARGET_BONES } = Retarget;
const REGION_LABELS = Object.freeze({ head:"頭", fingers:"指", torso:"胴体", leftArm:"左腕", rightArm:"右腕", leftLeg:"左脚", rightLeg:"右脚" });
const SOURCE_LABELS = Object.freeze({ measured:"計測", held:"保持", inferred:"補間", idle:"待機姿勢", unknown:"不明" });
const SOURCE_RANK = Object.freeze({ measured:0, held:1, inferred:2, idle:3, unknown:4 });
const REGION_JOINTS = Object.freeze({ head:[0,3,4,5,6], torso:[5,6,11,12], leftArm:[5,7,9], rightArm:[6,8,10],
  leftLeg:[11,13,15,17,18,19,23], rightLeg:[12,14,16,20,21,22,24] });

/** Aggregate the least certain source in each region without assuming missing evidence. */
export function aggregateAvatarSources(sources, regionOf = Retarget.boneRegion) {
  const result = Object.fromEntries(Object.keys(REGION_LABELS).map(name=>[name,"unknown"]));
  const seen = new Set();
  if (!sources || typeof sources !== "object" || typeof regionOf !== "function") return result;
  for (const [bone, value] of Object.entries(sources)) {
    const region = regionOf(bone);
    if (!Object.hasOwn(result,region)) continue;
    const kind = Object.hasOwn(SOURCE_RANK,value) ? value : "unknown";
    if (!seen.has(region) || SOURCE_RANK[kind] > SOURCE_RANK[result[region]]) result[region] = kind;
    seen.add(region);
  }
  return result;
}

/** Limit source-chip DOM updates to four checks per second. */
export function createAvatarSourceUpdater(elements, regionOf = Retarget.boneRegion) {
  let lastCheck = -Infinity;
  return (sources, now) => {
    if (!Number.isFinite(now) || now - lastCheck < 250) return;
    lastCheck = now;
    const regions = aggregateAvatarSources(sources,regionOf);
    for (const [region,label] of Object.entries(REGION_LABELS)) {
      const element = elements[region], kind = regions[region], text = `${label}: ${SOURCE_LABELS[kind]}`;
      if (element && element.textContent !== text) {
        element.textContent = text; element.className = `avatar-source avatar-source-${kind}`;
      }
    }
  };
}

/** Recreate stateful retargeting when the world or fill setting changes. */
export function createAvatarRetargetController(rest, fill = true, factory = Retarget.createRetargeter) {
  let currentFill = Boolean(fill), world = null, retarget = factory(rest,{ fill:currentFill });
  return {
    setFill(value) { value = Boolean(value); if (value !== currentFill) { currentFill = value; retarget = factory(rest,{ fill:currentFill }); } },
    setWorld(value) { if (value !== world) { world = value; retarget = factory(rest,{ fill:currentFill }); } },
    solve(data,dt) { return retarget(data,dt); },
  };
}

/** Missing, stale or explicitly untracked input should show the waiting notice. */
export function avatarWaiting(data, tracking) {
  return !data || !data.world || data.world === "none" || !Number.isFinite(data.age_ms) || data.age_ms < 0 || data.age_ms > 1000 || tracking === false;
}

const avatarJointPosition = joint => joint && joint.quality !== "Lost" && joint.quality !== "Unknown" && joint.tone !== "lost" && joint.visible !== false
  && Array.isArray(joint.position) && joint.position.length === 3 && joint.position.every(Number.isFinite) ? joint.position : null;

/** Keep only overlay segments with two finite, non-lost joints. */
export function avatarOverlaySegments(joints) {
  const result = [];
  for (const [a,b] of BONES) {
    const first = avatarJointPosition(joints?.[a]), second = avatarJointPosition(joints?.[b]);
    if (first && second) result.push([first,second]);
  }
  return result;
}

/** Do not label predicted or monocular input as a direct measurement. */
export function conservativeAvatarSources(sources, joints, regionOf = Retarget.boneRegion, head = null) {
  if (!sources || typeof sources !== "object" || typeof regionOf !== "function") return sources;
  const uncertain = new Set(Object.entries(REGION_JOINTS).filter(([,indices]) => indices.some(index => {
    const item = joints?.[index];
    return avatarJointPosition(item) && (["Monocular", "Inferred", "Predicted", "Provisional"].includes(item.mode) || ["diamond", "ring", "hollow"].includes(item.shape));
  })).map(([region])=>region));
  if (head?.visible && head.rotation && ["Vr","Face","Body"].includes(head.source) && !(head.age_ms>1000)) {
    uncertain.delete("head");
    if (["Monocular","Inferred","Predicted","Provisional"].includes(head.mode)) uncertain.add("head");
  }
  return Object.fromEntries(Object.entries(sources).map(([bone,kind])=>[bone,kind === "measured" && uncertain.has(regionOf(bone)) ? "inferred" : kind]));
}

/** Recover evidence labels preserved by the canvas preview's normalisation. */
export function avatarRetargetData(data) {
  const quality = item => item.quality ?? ({ high:"High", medium:"Low", low:"Low", lost:"Lost" })[item.tone];
  const mode = item => item.mode ?? ({ diamond:"Monocular", ring:"Predicted", hollow:"Provisional", circle:"MultiView" })[item.shape];
  const joint = item => item && ({ ...item, quality:quality(item), mode:mode(item) });
  const tracker = item => item && ({ ...item, quality:quality(item), rotation_quality:item.rotation_quality ?? (item.rotationVisible === false ? "Lost" : undefined) });
  return { ...data, joints:(data.joints || []).map(joint), trackers:(data.trackers || []).map(tracker), head:joint(data.head),
    hands:Object.fromEntries(["left","right"].map(side=>[side,joint(data.hands?.[side])])) };
}

/** Fit a front-facing perspective camera around the model bounds with a margin. */
export function avatarCameraFrame(bounds, aspect, fov = 40) {
  const centre = bounds.min.map((value,i)=>(value+bounds.max[i])/2);
  const size = bounds.min.map((value,i)=>Math.max(0,bounds.max[i]-value));
  const vertical = Math.tan(fov*Math.PI/360), horizontal = vertical*Math.max(.05,aspect);
  const distance = Math.max(.3,size[2]/2 + 1.15*Math.max(size[1]/2/vertical,size[0]/2/horizontal));
  return { centre, distance };
}
const reasons = { not_glb:"GLB形式のVRMファイルを選んでください。", not_vrm:"VRM形式の情報が見つかりません。",
  too_large:"VRMは128 MiB以下にしてください。", invalid_json:"VRM内の情報を読み取れません。", no_humanoid:"人型のボーン情報がありません。" };
export function avatarError(error) {
  if (error?.status === 404) return "このバージョンはVRM保存に未対応です。アプリを更新してください。";
  return Object.hasOwn(reasons,error?.reason) ? reasons[error.reason] : "VRMを読み込めませんでした。ファイルと接続を確認してください。";
}
export function checkAvatarFile(file) {
  if (!file || !/\.vrm$/i.test(file.name || "")) return "拡張子が .vrm のファイルを選んでください。";
  if (!Number.isFinite(file.size) || file.size <= 0) return "空のファイルは読み込めません。";
  return file.size > AVATAR_LIMIT ? reasons.too_large : "";
}
/** Reject external resource references before the loader can resolve them. */
export function inspectAvatarBytes(bytes) {
  if (!(bytes instanceof ArrayBuffer) || bytes.byteLength < 20 || bytes.byteLength > AVATAR_LIMIT) throw new Error("invalid VRM");
  const view = new DataView(bytes), size = view.getUint32(12,true);
  if (view.getUint32(0,true) !== 0x46546c67 || view.getUint32(4,true) !== 2 || view.getUint32(8,true) !== bytes.byteLength
    || view.getUint32(16,true) !== 0x4e4f534a || size > bytes.byteLength-20) throw new Error("invalid GLB");
  const json = JSON.parse(new TextDecoder().decode(new Uint8Array(bytes,20,size)));
  if (json.buffers?.some(buffer=>buffer.uri !== undefined)) throw new Error("GLB buffers must be embedded");
  const walk = value => {
    if (!value || typeof value !== "object") return;
    for (const [key,item] of Object.entries(value)) {
      if (key === "uri" && (typeof item !== "string" || !/^data:/i.test(item))) throw new Error("external resource");
      if (typeof item === "object") walk(item);
    }
  };
  walk(json); return json;
}

/** Owns the optional VRM view; the runtime is imported only on explicit opening. */
export function createAvatarPanel({ document:doc, window:win, request, binaryRequest, modeChanged = () => {},
  avatarFilePrompt = () => "128 MiB以下の .vrm を選んでください。",
  loadRuntime = () => import('./vendor/vrm-runtime.js'), createView = createAvatarView, now = () => globalThis.performance.now() }) {
  const $ = id => doc.getElementById(id), host = $("avatar-view");
  const updateSources = createAvatarSourceUpdater(Object.fromEntries(Object.keys(REGION_LABELS).map(region=>[region,$(`avatar-source-${region}`)])));
  let runtime = null, view = null, info = null, mode = "skeleton", visible = false, busy = false, loadId = 0, infoLoaded = false;
  let controller = null, opening = false;
  const status = text => { $("avatar-status").textContent = text; };
  function controls() {
    $("avatar-file").disabled = busy; $("avatar-delete").disabled = busy || !info?.present;
    $("avatar-vrm").disabled = busy || !info?.present;
    $("avatar-skeleton").setAttribute("aria-pressed",String(mode === "skeleton"));
    $("avatar-vrm").setAttribute("aria-pressed",String(mode === "vrm"));
    $("avatar-options").hidden = mode !== "vrm"; $("avatar-tools").hidden = mode !== "vrm";
    $("avatar-sources").hidden = mode !== "vrm"; host.hidden = mode !== "vrm";
    $("preview-canvas").hidden = mode === "vrm";
    $("preview-skeleton-tools").hidden = mode === "vrm";
    $("preview-help").hidden = mode === "vrm"; $("preview-legend").hidden = mode === "vrm";
  }
  function dispose() { loadId++; controller?.abort(); controller = null; view?.dispose(); view = null; opening = false; $("avatar-waiting").hidden = false; }
  function skeleton() { dispose(); mode = "skeleton"; controls(); modeChanged(mode); status(info?.present ? "骨格表示です。「VRM」で動きを確認できます。" : avatarFilePrompt()); }
  async function refreshInfo() {
    try {
      info = await request("/api/admin/avatar/info"); infoLoaded = true;
      $("avatar-info").textContent = info?.present ? `${typeof info.title === "string" && info.title.trim() ? info.title.slice(0,120) : "タイトルなし"} · VRM ${info.vrm_version === "0.x" ? "0.x" : info.vrm_version === "1.x" ? "1.x" : "—"} · ${Number.isFinite(info.size) ? (info.size/1048576).toFixed(1) : "—"} MiB` : "VRMはまだ読み込まれていません。";
    } catch (error) { status(avatarError(error)); }
    controls();
  }
  async function open() {
    if (opening || busy || view || !info?.present || !visible || doc.hidden) return;
    dispose(); opening = true; const id = loadId, own = new AbortController(); controller = own;
    status("VRM表示を準備中…");
    let candidate = null;
    try {
      runtime ||= await loadRuntime();
      if (id !== loadId || !visible || doc.hidden) return;
      const bytes = await binaryRequest("/api/admin/avatar","GET",undefined,own.signal);
      if (id !== loadId || !visible || doc.hidden) return;
      inspectAvatarBytes(bytes);
      candidate = await createView(runtime,host,bytes,win,() => {
        skeleton(); status("WebGLを利用できません。骨格表示で確認してください。");
      },$("avatar-fill").checked);
      if (id !== loadId || !visible || doc.hidden) { candidate.dispose(); return; }
      view = candidate; candidate = null; mode = "vrm"; controls(); modeChanged(mode);
      status("VRM表示中。動作は表示用の目安です。");
    } catch (error) {
      candidate?.dispose();
      if (id !== loadId) return;
      skeleton(); status(error?.status ? avatarError(error) : "VRM表示不可。WebGLとファイルを確認。骨格表示を継続。");
    } finally { if (id === loadId) { opening = false; controller = null; } }
  }
  $("avatar-file").addEventListener("change",async () => {
    if (busy) return;
    const file = $("avatar-file").files?.[0], error = checkAvatarFile(file);
    if (error) { status(error); $("avatar-file").value = ""; return; }
    busy = true; controls(); status("VRMをこのPCに保存中…");
    try {
      await binaryRequest("/api/admin/avatar","PUT",file);
      skeleton(); await refreshInfo(); status("VRMを保存しました。「VRM」で動きを確認できます。");
    } catch (error) { status(avatarError(error)); }
    finally { busy = false; $("avatar-file").value = ""; controls(); }
  });
  $("avatar-delete").addEventListener("click",async () => {
    if (busy || !info?.present || !win.confirm("このPCに保存したVRMを削除しますか？")) return;
    busy = true; controls(); status("VRMを削除中…");
    try { await request("/api/admin/avatar","DELETE"); skeleton(); info = { present:false }; await refreshInfo(); status("VRMを削除しました。"); }
    catch (error) { status(avatarError(error)); }
    finally { busy = false; controls(); }
  });
  $("avatar-skeleton").addEventListener("click",skeleton);
  $("avatar-vrm").addEventListener("click",open);
  $("avatar-fill").addEventListener("change",() => view?.setFill($("avatar-fill").checked));
  for (const direction of ["front","side","top","reset"]) $("avatar-"+direction).addEventListener("click",() => view?.setView(direction));
  doc.addEventListener("visibilitychange",() => { view?.pause(); if (doc.hidden && opening) dispose(); });
  win.addEventListener("pagehide",skeleton);
  controls();
  return {
    setVisible(value) { visible = Boolean(value); if (!visible) skeleton(); else if (!infoLoaded && !busy) void refreshInfo(); },
    render(data,dt) {
      if (mode !== "vrm" || !visible || doc.hidden || !view) return;
      const pose = view.render(data,dt,$("avatar-overlay").checked,$("avatar-mirror").checked,$("avatar-follow").checked);
      $("avatar-waiting").hidden = !avatarWaiting(data,pose?.tracking);
      updateSources(conservativeAvatarSources(pose?.sources,data.joints,Retarget.boneRegion,data.head),now());
    },
    dispose:skeleton,
  };
}

function releaseScene(scene) {
  const disposed = new Set();
  const release = resource => { if (resource?.dispose && !disposed.has(resource)) { disposed.add(resource); resource.dispose(); } };
  scene?.traverse(node => {
    release(node.geometry); release(node.skeleton?.boneTexture);
    for (const material of Array.isArray(node.material) ? node.material : [node.material]) if (material) {
      for (const value of Object.values(material)) if (value?.isTexture) { value.source?.data?.close?.(); release(value); }
      for (const uniform of Object.values(material.uniforms || {})) if (uniform?.value?.isTexture) release(uniform.value);
      release(material);
    }
  });
}

/** Build the VRM scene; the caller owns its lifetime and frame scheduling. */
export async function createAvatarView(T,host,bytes,win,onContextLost,fill = true,retargetFactory = Retarget.createRetargeter) {
  const scene = new T.Scene(), camera = new T.PerspectiveCamera(40,1,.02,100), renderer = new T.WebGLRenderer({ antialias:true,alpha:false });
  let vrm = null, orbit = null, disposed = false;
  const lost = event => { event.preventDefault(); if (!disposed) onContextLost(); };
  const dispose = () => {
    if (disposed) return; disposed = true; renderer.domElement.removeEventListener("webglcontextlost",lost);
    orbit?.dispose(); releaseScene(scene); vrm?.springBoneManager?.reset?.();
    renderer.dispose(); renderer.forceContextLoss(); renderer.domElement.remove();
  };
  try {
    renderer.outputColorSpace = T.SRGBColorSpace;
    renderer.setPixelRatio(Math.min(win.devicePixelRatio || 1,2));
    renderer.domElement.setAttribute("aria-label","VRM動作プレビュー。ドラッグで回転、ホイールで拡大縮小"); renderer.domElement.tabIndex = 0;
    renderer.domElement.addEventListener("webglcontextlost",lost);
    const loader = new T.GLTFLoader();
    // Keep URL policy and load errors private to this loader, not the runtime default.
    loader.manager = new loader.manager.constructor();
    const imageUrls = new Set(); let textureFailed = false;
    Object.assign(loader.manager,{ onError:() => { textureFailed = true; } });
    // Loader-generated blob images and embedded data are the only resources admitted.
    loader.manager.setURLModifier(url => { if (/^blob:/i.test(url)) { imageUrls.add(url); return url; } if (/^data:/i.test(url)) return url; throw new Error("external resource"); });
    loader.register(parser => {
      // BitmapLoader normally fetches blob URLs, which the admin connect CSP refuses.
      // Decode through an image element (img-src blob:) without changing the policy.
      const imageLoader = parser.textureLoader;
      if (imageLoader.isImageBitmapLoader) imageLoader.load = (url,loaded,_progress,failed) => {
        const image = win.document.createElement("img"), owned = [];
        const reject = error => { textureFailed = true; failed(error); };
        try {
          if (/^data:image\//i.test(url)) {
            const comma = url.indexOf(","), meta = url.slice(0,comma), payload = url.slice(comma+1);
            const decoded = /;base64$/i.test(meta) ? win.atob(payload) : decodeURIComponent(payload);
            const bytes = Uint8Array.from(decoded,c=>c.charCodeAt(0));
            url = URL.createObjectURL(new Blob([bytes],{type:meta.slice(5).split(";")[0]})); owned.push(url);
          }
          image.src = loader.manager.resolveURL(url);
          image.decode().then(()=>win.createImageBitmap(image,{...imageLoader.options,colorSpaceConversion:"none"})).then(loaded,reject)
            .finally(()=>{ image.removeAttribute("src"); owned.forEach(url=>URL.revokeObjectURL(url)); });
        } catch (error) { owned.forEach(url=>URL.revokeObjectURL(url)); reject(error); }
        return image;
      };
      return new T.VRMLoaderPlugin(parser);
    });
    const gltf = await new Promise((resolve,reject) => loader.parse(bytes,"",resolve,reject)).finally(()=>imageUrls.forEach(url=>URL.revokeObjectURL(url)));
    scene.add(gltf.scene); vrm = gltf.userData.vrm;
    if (textureFailed) throw new Error("embedded texture unavailable");
    if (!vrm?.humanoid) throw new Error("missing humanoid");
    T.VRMUtils.removeUnnecessaryVertices(gltf.scene); T.VRMUtils.combineSkeletons(gltf.scene); T.VRMUtils.rotateVRM0(vrm);
    const holder = new T.Group(); scene.remove(gltf.scene); holder.add(gltf.scene); holder.rotation.y = Math.PI; scene.add(holder);
    scene.updateMatrixWorld(true);
    const nodes = Object.fromEntries(RETARGET_BONES.map(name=>[name,vrm.humanoid.getNormalizedBoneNode(name)]).filter(([,node])=>node));
    if (!nodes.hips) throw new Error("missing hips");
    const rest = { positions:{}, rotations:{}, localRotations:{}, parents:{}, rootRotation:nodes.hips.parent.getWorldQuaternion(new T.Quaternion()).toArray() };
    const lookup = new Map(Object.entries(nodes).map(([name,node])=>[node,name]));
    for (const [name,node] of Object.entries(nodes)) {
      rest.positions[name] = node.getWorldPosition(new T.Vector3()).toArray();
      rest.rotations[name] = node.getWorldQuaternion(new T.Quaternion()).toArray(); rest.localRotations[name] = node.quaternion.toArray();
      let p = node.parent; while (p && !lookup.has(p)) p = p.parent; rest.parents[name] = lookup.get(p) || null;
    }
    const bounds = { min:[Infinity,Infinity,Infinity], max:[-Infinity,-Infinity,-Infinity] };
    gltf.scene.traverse(node => {
      if (!node.isMesh || !node.geometry?.attributes?.position) return;
      node.frustumCulled = false; // Hip translation must not use a stale rest-pose bound.
      node.geometry.computeBoundingBox(); const box = node.geometry.boundingBox;
      if (!box) return;
      for (const x of [box.min.x,box.max.x]) for (const y of [box.min.y,box.max.y]) for (const z of [box.min.z,box.max.z]) {
        const point = new T.Vector3(x,y,z).applyMatrix4(node.matrixWorld).toArray();
        if (point.every(Number.isFinite)) for (let i=0; i<3; i++) {
          bounds.min[i] = Math.min(bounds.min[i],point[i]); bounds.max[i] = Math.max(bounds.max[i],point[i]);
        }
      }
    });
    const hip = rest.positions.hips;
    if (!bounds.min.every(Number.isFinite) || !bounds.max.every(Number.isFinite) || bounds.max[1]-bounds.min[1] < .05) {
      bounds.min = [hip[0]-.5,hip[1]-1,hip[2]-.3]; bounds.max = [hip[0]+.5,hip[1]+1,hip[2]+.3];
    }
    rest.floorY = bounds.min[1];
    const retarget = createAvatarRetargetController(rest,fill,retargetFactory);
    let currentHip = hip.slice(), frameHip = hip.slice(), needsFit = true;
    host.append(renderer.domElement); orbit = new T.OrbitControls(camera,renderer.domElement);
    orbit.minDistance = .3; orbit.maxDistance = 30; orbit.enableDamping = false;
    const fit = () => {
      const frame = avatarCameraFrame(bounds,camera.aspect), shift = currentHip.map((value,i)=>value-hip[i]);
      orbit.target.fromArray(frame.centre.map((value,i)=>value+shift[i]));
      camera.position.copy(orbit.target).add(new T.Vector3(0,0,-frame.distance));
      orbit.maxDistance = Math.max(30,frame.distance*2); orbit.update(); frameHip = currentHip.slice(); needsFit = false;
    };
    const ambient = new T.AmbientLight(0xffffff,.95), light = new T.DirectionalLight(0xffffff,1.35), fillLight = new T.DirectionalLight(0xffffff,.35);
    light.position.set(-2,4,-3); fillLight.position.set(2,2,3); scene.add(ambient,light,fillLight);
    const grid = new T.GridHelper(10,10,0xffffff,0xffffff); scene.add(grid);
    // A vertex-alpha fan gives the contact disc a transparent edge without textures.
    const shadowGeometry = new T.BufferGeometry(), shadowPositions = [], shadowColours = [], steps = 32;
    const shadowVertex = (x,z,alpha) => { shadowPositions.push(x,0,z); shadowColours.push(0,0,0,alpha); };
    for (let i=0; i<steps; i++) {
      const a = i*2*Math.PI/steps, b = (i+1)*2*Math.PI/steps;
      shadowVertex(0,0,1); shadowVertex(Math.cos(b),Math.sin(b),0); shadowVertex(Math.cos(a),Math.sin(a),0);
    }
    shadowGeometry.setAttribute("position",new T.Float32BufferAttribute(shadowPositions,3));
    shadowGeometry.setAttribute("color",new T.Float32BufferAttribute(shadowColours,4));
    const shadowMaterial = new T.MeshBasicMaterial({ vertexColors:true,transparent:true,opacity:.3,depthWrite:false });
    const shadow = new T.Mesh(shadowGeometry,shadowMaterial), radius = Math.max(.2,Math.min(.6,(bounds.max[1]-bounds.min[1])*.24));
    shadow.scale.set(radius,1,radius); scene.add(shadow);
    const geometry = new T.BufferGeometry(), attribute = new T.Float32BufferAttribute(new Float32Array(BONES.length*6),3); geometry.setAttribute("position",attribute);
    const overlay = new T.LineSegments(geometry,new T.LineBasicMaterial({ color:0x26c2b1,transparent:true,opacity:.35,depthTest:false })); overlay.frustumCulled = false; overlay.renderOrder = 10; scene.add(overlay);
    let lastWidth = 0, lastHeight = 0, previousWorld = null, framed = false;
    return {
      pause() { /* The preview owns animation scheduling; no background loop here. */ },
      setFill(value) { retarget.setFill(value); },
      setView(direction) {
        if (direction === "reset") { fit(); return; }
        const distance = Math.max(.3,camera.position.distanceTo(orbit.target));
        const offset = direction === "side" ? [distance,0,0] : direction === "top" ? [0,distance,.001] : [0,0,-distance];
        camera.position.copy(orbit.target).add(new T.Vector3(...offset)); orbit.update();
      },
      render(data,dt,showSkeleton,mirror,follow) {
        if (disposed) return;
        const box = host.getBoundingClientRect(); if (!box.width || !box.height) return;
        const width = Math.round(box.width), h = Math.round(box.height);
        if (width !== lastWidth || h !== lastHeight) {
          renderer.setSize(width,h,false); camera.aspect = width/h; camera.updateProjectionMatrix(); lastWidth = width; lastHeight = h;
        }
        host.classList.toggle("avatar-mirrored",mirror);
        const css = win.getComputedStyle(host); scene.background = new T.Color(css.getPropertyValue("--preview-background").trim() || "#f4f8fa");
        grid.material.color.set(css.getPropertyValue("--preview-grid").trim() || "#cedbdd");
        const floor = Number.isFinite(data.floor_y) ? data.floor_y : 0; grid.position.y = floor;
        const stale = avatarWaiting(data);
        if (data.world !== previousWorld) { retarget.setWorld(data.world); previousWorld = data.world; framed = false; }
        const input = avatarRetargetData(data), elapsed = Math.min(.1,Math.max(0,Number.isFinite(dt) ? dt : 0));
        const pose = retarget.solve(stale ? { ...input,joints:[],trackers:[] } : input,elapsed);
        if (Array.isArray(pose?.hipsPosition) && pose.hipsPosition.length === 3 && pose.hipsPosition.every(Number.isFinite)) currentHip = pose.hipsPosition.slice();
        if (needsFit) fit();
        const hipsVisible = [11,12].every(i => avatarJointPosition(data.joints?.[i]));
        if (!stale && pose?.tracking !== false && !framed && hipsVisible) {
          const shift = new T.Vector3(...currentHip).sub(new T.Vector3(...frameHip));
          camera.position.add(shift); orbit.target.add(shift); frameHip = currentHip.slice(); framed = true;
        }
        for (const [name,q] of Object.entries(pose?.rotations || {})) nodes[name]?.quaternion.fromArray(q);
        // VRM's normalized hips expects a position in its actual parent's frame.
        nodes.hips.parent.updateWorldMatrix(true,false);
        nodes.hips.position.copy(nodes.hips.parent.worldToLocal(new T.Vector3(...currentHip)));
        vrm.update(elapsed); scene.updateMatrixWorld(true);
        shadow.position.set(currentHip[0],floor+.005,currentHip[2]);
        const standingHip = Math.max(.2,hip[1]-rest.floorY), lift = Math.max(0,currentHip[1]-floor-standingHip);
        shadowMaterial.opacity = .3*Math.max(0,1-lift/standingHip);
        overlay.visible = showSkeleton && !stale;
        let count = 0;
        if (overlay.visible) for (const [first,second] of avatarOverlaySegments(data.joints)) {
          attribute.setXYZ(count++,...first); attribute.setXYZ(count++,...second);
        }
        geometry.setDrawRange(0,count); attribute.needsUpdate = true;
        if (follow) {
          const shift = new T.Vector3(...currentHip).sub(orbit.target).multiplyScalar(1-Math.exp(-6*elapsed));
          orbit.target.add(shift); camera.position.add(shift); frameHip = currentHip.slice();
        }
        orbit.update(); renderer.render(scene,camera);
        return pose;
      }, dispose,
    };
  } catch (error) { dispose(); throw error; }
}
