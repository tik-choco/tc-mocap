import test from "node:test";
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { checkAvatarFile, avatarError, inspectAvatarBytes, createAvatarPanel, AVATAR_LIMIT,
  aggregateAvatarSources, createAvatarSourceUpdater, createAvatarRetargetController, avatarWaiting,
  avatarOverlaySegments, avatarRetargetData, avatarCameraFrame, conservativeAvatarSources, createAvatarView } from "../avatar.js";
import { BONES } from "../view3d.js";
import { previewFixture } from "./preview-fixture.mjs";

function glb(json) {
  const text=new TextEncoder().encode(JSON.stringify(json)), size=Math.ceil(text.length/4)*4, bytes=new ArrayBuffer(20+size), v=new DataView(bytes);
  v.setUint32(0,0x46546c67,true); v.setUint32(4,2,true); v.setUint32(8,bytes.byteLength,true); v.setUint32(12,size,true); v.setUint32(16,0x4e4f534a,true);
  new Uint8Array(bytes,20).fill(32); new Uint8Array(bytes,20,text.length).set(text); return bytes;
}
test("avatar precheck bounds extension/size and translates server reasons",()=>{
  assert.equal(checkAvatarFile({name:"avatar.VRM",size:AVATAR_LIMIT}),"");
  for (const file of [null,{name:"a.glb",size:1},{name:"a.vrm",size:0},{name:"a.vrm",size:AVATAR_LIMIT+1}]) assert.ok(checkAvatarFile(file));
  for (const reason of ["not_glb","not_vrm","too_large","invalid_json","no_humanoid"]) assert.match(avatarError({reason}),/[ぁ-んァ-ン一-龯]/);
  assert.match(avatarError({status:404}),/未対応/);
});
test("loader preflight accepts embedded GLB and refuses remote or relative resources",()=>{
  const json={asset:{version:"2.0"},buffers:[{byteLength:4}],images:[{bufferView:0}]};
  assert.deepEqual(inspectAvatarBytes(glb(json)),json);
  for(const uri of ["/api/admin/avatar","..\/image.png", "\u0068ttps:"+"/"+"/example.com/image.png"]) assert.throws(()=>inspectAvatarBytes(glb({...json,images:[{uri}]})));
  assert.throws(()=>inspectAvatarBytes(new ArrayBuffer(20))); assert.throws(()=>inspectAvatarBytes(glb(json).slice(0,-1)));
  assert.throws(()=>inspectAvatarBytes(glb({...json,buffers:[{uri:"data:application/octet-stream;base64,AA=="}]})));
});
function harness({unsupported=false,failRuntime=false,createView,now}={}) {
  const elements=new Map(), listeners={}, calls=[]; let imports=0, confirmed=false;
  const element=id=>elements.get(id) || (elements.set(id,{hidden:false,disabled:false,checked:id === "avatar-fill",value:"",events:{},setAttribute(k,v){this[k]=v;},addEventListener(k,fn){this.events[k]=fn;},textContent:""}),elements.get(id));
  const doc={hidden:false,getElementById:element,addEventListener(k,fn){listeners[k]=fn;}};
  const win={confirm:()=>confirmed,addEventListener(){}};
  const panel=createAvatarPanel({document:doc,window:win,request:async(path,method)=>{
    calls.push({path,method}); if(unsupported) throw Object.assign(new Error(),{status:404});
    return path.endsWith("info") ? {present:true,title:"<b>title</b>",vrm_version:"1.x",size:1024} : null;
  },binaryRequest:async(path,method,body)=>{calls.push({path,method,body});return glb({asset:{version:"2.0"}});},loadRuntime:async()=>{imports++; if(failRuntime) throw new Error(); return {};},createView,now});
  return {panel,element,calls,doc,listeners,confirm:()=>{confirmed=true;},imports:()=>imports};
}
const settle=()=>new Promise(resolve=>setImmediate(resolve));
test("avatar runtime stays lazy, missing API is concise, and import failure retains skeleton",async()=>{
  const page=harness({failRuntime:true}); page.panel.setVisible(true); await settle(); assert.equal(page.imports(),0);
  assert.match(page.element("avatar-info").textContent,/<b>title<\/b>.*1.x/);
  await page.element("avatar-vrm").events.click(); assert.equal(page.imports(),1); assert.equal(page.element("preview-canvas").hidden,false); assert.match(page.element("avatar-status").textContent,/骨格表示/);
  const old=harness({unsupported:true}); old.panel.setVisible(true); await settle(); assert.match(old.element("avatar-status").textContent,/未対応/);
});
test("file upload is raw, validation precedes upload, and deletion requires confirmation",async()=>{
  const page=harness(); page.panel.setVisible(true); await settle();
  page.element("avatar-file").files=[{name:"bad.txt",size:10}]; await page.element("avatar-file").events.change(); assert.equal(page.calls.some(c=>c.method==="PUT"),false);
  const file={name:"avatar.vrm",size:1024}; page.element("avatar-file").files=[file]; await page.element("avatar-file").events.change();
  assert.equal(page.calls.find(c=>c.method==="PUT").body,file);
  await page.element("avatar-delete").events.click(); assert.equal(page.calls.some(c=>c.method==="DELETE"),false);
  page.confirm(); await page.element("avatar-delete").events.click(); assert.equal(page.calls.some(c=>c.method==="DELETE"),true);
});

test("source regions use the worst state, with unavailable or unknown evidence marked unknown",()=>{
  const region = bone=>({ head:"head", neck:"head", spine:"torso", arm:"leftArm", leg:"leftLeg" })[bone];
  const sources = { head:"measured", neck:"held", spine:"measured", arm:"inferred", leg:"idle", ignored:"measured" };
  assert.deepEqual(aggregateAvatarSources(sources,region),{head:"held",fingers:"unknown",torso:"measured",leftArm:"inferred",rightArm:"unknown",leftLeg:"idle",rightLeg:"unknown"});
  assert.equal(aggregateAvatarSources({...sources,neck:"inferred"},region).head,"inferred");
  assert.equal(aggregateAvatarSources({...sources,neck:"idle"},region).head,"idle");
  assert.equal(aggregateAvatarSources({...sources,neck:"new-kind"},region).head,"unknown");
  assert.equal(aggregateAvatarSources(sources,null).head,"unknown");
  assert.equal(aggregateAvatarSources(null,region).head,"unknown");
});

test("chip updates are throttled and unchanged labels are never rewritten",()=>{
  const names=["head","torso","leftArm","rightArm","leftLeg","rightLeg"], writes=[];
  const elements=Object.fromEntries(names.map(name=>{
    let text=""; return [name,{ get textContent(){return text;},set textContent(value){text=value;writes.push([name,value]);},className:"" }];
  }));
  const update=createAvatarSourceUpdater(elements,bone=>bone === "head" ? "head" : undefined);
  update({head:"measured"},0); assert.equal(elements.head.textContent,"頭: 計測"); assert.equal(writes.length,6);
  update({head:"inferred"},100); update({head:"inferred"},249); assert.equal(writes.length,6);
  update({head:"inferred"},250); assert.equal(elements.head.textContent,"頭: 補間"); assert.equal(writes.length,7);
  assert.equal(elements.head.className,"avatar-source avatar-source-inferred");
  update({head:"inferred"},500); assert.equal(writes.length,7);
  update({head:"idle"},749); assert.equal(writes.length,7);
  update({head:"idle"},750); assert.equal(elements.head.textContent,"頭: 待機姿勢"); assert.equal(writes.length,8);
});

test("fill toggle and world changes recreate the stateful retargeter with the selected flag",async()=>{
  const calls=[], rest={positions:{}}, controller=createAvatarRetargetController(rest,true,(input,options)=>{
    calls.push({input,...options}); return ()=>({rotations:{},hipsPosition:[0,1,0],tracking:true});
  });
  const view={render:()=>controller.solve({},.016),setFill:value=>controller.setFill(value),setView(){},dispose(){},pause(){}};
  const page=harness({createView:async(_runtime,_host,_bytes,_win,_lost,fill)=>{assert.equal(fill,true);return view;}});
  page.panel.setVisible(true); await settle(); await page.element("avatar-vrm").events.click();
  assert.deepEqual(calls.map(call=>call.fill),[true]);
  page.element("avatar-fill").checked=false; page.element("avatar-fill").events.change();
  assert.deepEqual(calls.map(call=>call.fill),[true,false]);
  page.element("avatar-fill").events.change(); assert.equal(calls.length,2);
  controller.setWorld("vr"); assert.deepEqual(calls.map(call=>call.fill),[true,false,false]);
  controller.setWorld("vr"); assert.equal(calls.length,3);
  page.element("avatar-fill").checked=true; page.element("avatar-fill").events.change();
  assert.deepEqual(calls.map(call=>call.fill),[true,false,false,true]);
});

test("waiting notice follows tracking and stale input, then clears when tracking returns",async()=>{
  let tracking=false, time=0;
  const view={render:()=>({tracking,rotations:{},hipsPosition:[0,1,0]}),setFill(){},setView(){},dispose(){},pause(){}};
  const page=harness({createView:async()=>view,now:()=>time}); page.panel.setVisible(true); await settle(); await page.element("avatar-vrm").events.click();
  const data={world:"vr",age_ms:50};
  page.panel.render(data,.016); assert.equal(page.element("avatar-waiting").hidden,false);
  tracking=true; time=300; page.panel.render(data,.016); assert.equal(page.element("avatar-waiting").hidden,true);
  page.panel.render({...data,age_ms:1001},.016); assert.equal(page.element("avatar-waiting").hidden,false);
  page.panel.render({...data,world:"none"},.016); assert.equal(page.element("avatar-waiting").hidden,false);
  page.panel.render(data,.016); assert.equal(page.element("avatar-waiting").hidden,true);
  assert.equal(avatarWaiting({...data,age_ms:1000},undefined),false);
  for (const bad of [null,undefined,Infinity,-1]) assert.equal(avatarWaiting({...data,age_ms:bad},true),true);
});

test("overlay excludes null and Lost joints in raw or normalised preview data",()=>{
  const [a,b]=BONES[0], joints=Array(25).fill(null);
  joints[a]={position:[0,1,0],quality:"High"}; joints[b]={position:[1,1,0],quality:"High"};
  assert.equal(avatarOverlaySegments(joints).length,1);
  joints[a]={position:[0,1,0],quality:"Lost"}; assert.equal(avatarOverlaySegments(joints).length,0);
  joints[a]={position:[0,1,0],tone:"lost",visible:false}; assert.equal(avatarOverlaySegments(joints).length,0);
  joints[a]=null; assert.equal(avatarOverlaySegments(joints).length,0);
  joints[a]={position:[0,1,NaN],quality:"High"}; assert.equal(avatarOverlaySegments(joints).length,0);
});

test("predicted or monocular evidence is not presented as direct measurement",()=>{
  const region=bone=>({head:"head",leftUpperArm:"leftArm",rightUpperArm:"rightArm",hips:"torso"})[bone];
  const joints=Array(25).fill(null);
  joints[0]={position:[0,1,0],shape:"ring",visible:true};
  joints[7]={position:[-1,1,0],mode:"Monocular",quality:"High"};
  joints[8]={position:[1,1,0],mode:"Predicted",quality:"Lost"};
  assert.deepEqual(conservativeAvatarSources({head:"measured",leftUpperArm:"measured",rightUpperArm:"measured",hips:"held"},joints,region),
    {head:"inferred",leftUpperArm:"inferred",rightUpperArm:"measured",hips:"held"});
  assert.equal(conservativeAvatarSources(undefined,joints,region),undefined);
});

test("default fill and the labelled, non-live status group are present in the page",async()=>{
  const html=await readFile(new URL("../index.html",import.meta.url),"utf8");
  assert.match(html,/<input id="avatar-fill" type="checkbox" checked>/);
  const group=html.match(/<div class="avatar-source-list"[^>]*>[\s\S]*?<\/div>/)?.[0];
  assert.match(group,/aria-label="部位ごとの動きの状態"/); assert.doesNotMatch(group,/aria-live/);
  assert.equal((group.match(/id="avatar-source-/g) || []).length,7);
  const partial=previewFixture({partial:true}), normal=previewFixture();
  assert.equal(partial.joints[7].quality,"Lost"); assert.equal(partial.joints[15].position,null);
  assert.equal(partial.trackers.length,1); assert.equal(normal.trackers.length,3);
});

test("retarget input preserves normalised prediction modes and perspective framing fits width and height",()=>{
  const data=avatarRetargetData({joints:[{tone:"low",shape:"diamond"},{tone:"high",shape:"ring"},{tone:"lost",visible:false}],trackers:[{tone:"high",rotationVisible:false}]});
  assert.equal(data.joints[0].mode,"Monocular"); assert.equal(data.joints[1].mode,"Predicted"); assert.equal(data.joints[2].quality,"Lost");
  assert.equal(data.trackers[0].rotation_quality,"Lost");
  assert.equal(avatarRetargetData({joints:[{tone:"medium"}],trackers:[]}).joints[0].quality,"Low");
  const bounds={min:[-1,0,-.2],max:[1,2,.2]}, landscape=avatarCameraFrame(bounds,2), portrait=avatarCameraFrame(bounds,.5);
  assert.deepEqual(landscape.centre,[0,1,0]); assert.ok(portrait.distance > landscape.distance);
  assert.ok(landscape.distance > .2 + 1/Math.tan(20*Math.PI/180));
});

test("provisional points survive the avatar boundary and never label a region as measured",()=>{
  const data=avatarRetargetData({world:"provisional",joints:[null,null,null,null,null,
    {position:[-.2,1.4,0],tone:"medium",shape:"hollow",visible:true}],trackers:[]});
  assert.equal(data.joints[5].mode,"Provisional"); assert.equal(data.joints[5].quality,"Low");
  assert.deepEqual(conservativeAvatarSources({leftUpperArm:"measured",hips:"measured"},data.joints),
    {leftUpperArm:"inferred",hips:"inferred"});
  const raw=avatarRetargetData({joints:[{position:[0,1,0],quality:"Degraded",mode:"Provisional"}]});
  assert.equal(raw.joints[0].quality,"Degraded"); assert.equal(raw.joints[0].mode,"Provisional");
});

test("VRM scene frames, orbits, follows, draws the contact shadow and disposes resources",async()=>{
  const three=await import("../vendor/vrm-runtime.js"), root=new three.Group(), hips=new three.Group();
  hips.position.set(0,1,0); root.add(hips);
  const modelGeometry=new three.BufferGeometry();
  modelGeometry.setAttribute("position",new three.Float32BufferAttribute([-.4,0,-.2,.4,0,.2,0,2,0],3));
  root.add(new three.Mesh(modelGeometry,new three.MeshBasicMaterial()));
  const vrm={humanoid:{getNormalizedBoneNode:name=>name === "hips" ? hips : null},update(){},springBoneManager:{reset(){}}};
  class Manager { setURLModifier(fn){this.modifier=fn;} }
  class Loader { constructor(){this.manager=new Manager();} register(){} parse(_bytes,_path,done){done({scene:root,userData:{vrm}});} }
  let renderer, orbit;
  class Renderer {
    constructor(){renderer=this;this.domElement={events:{},setAttribute(){},addEventListener(k,fn){this.events[k]=fn;},removeEventListener(k){delete this.events[k];},remove(){this.removed=true;}};}
    setPixelRatio(){} setSize(w,h){this.width=w;this.height=h;} render(scene,camera){this.scene=scene;this.camera=camera;}
    dispose(){this.disposed=true;} forceContextLoss(){this.lost=true;}
  }
  class Orbit {
    constructor(camera){orbit=this;this.camera=camera;this.target=new three.Vector3();}
    update(){this.camera.lookAt(this.target);} dispose(){this.disposed=true;}
  }
  const T={...three,GLTFLoader:Loader,WebGLRenderer:Renderer,OrbitControls:Orbit,
    VRMUtils:{removeUnnecessaryVertices(){},combineSkeletons(){},rotateVRM0(){}}};
  const host={append(canvas){this.canvas=canvas;},getBoundingClientRect(){return {width:800,height:400};},classList:{toggle(){}}};
  const win={devicePixelRatio:1,getComputedStyle:()=>({getPropertyValue:name=>name === "--preview-grid" ? "#3a555e" : "#15262b"})};
  let hip=[0,1,0]; const fills=[];
  const factory=(_rest,{fill})=>{fills.push(fill);return ()=>({rotations:{},hipsPosition:hip,sources:{hips:"measured"},tracking:true});};
  const view=await createAvatarView(T,host,new ArrayBuffer(0),win,()=>{},true,factory);
  const joints=Array(25).fill(null), [a,b]=BONES[0];
  joints[a]={position:[0,1,0],quality:"High"}; joints[b]={position:[1,1,0],quality:"High"};
  joints[11]={position:[-.1,1,0],quality:"High"}; joints[12]={position:[.1,1,0],quality:"High"};
  const data={world:"vr",age_ms:20,floor_y:0,joints,trackers:[]};
  view.render(data,.016,true,false,false);
  assert.ok(renderer.camera.position.z < orbit.target.z);
  assert.ok(Math.abs(orbit.target.y-1)<1e-9);
  const shadow=renderer.scene.children.find(node=>node.isMesh && node.geometry.getAttribute("color")?.itemSize === 4);
  assert.ok(shadow); assert.equal(shadow.position.y,.005); assert.ok(shadow.material.opacity > 0);
  const overlay=renderer.scene.children.find(node=>node.type === "LineSegments");
  assert.equal(overlay.geometry.drawRange.count,2*avatarOverlaySegments(joints).length);
  assert.equal(renderer.scene.children.find(node=>node.type === "GridHelper").material.color.getHexString(),new three.Color("#3a555e").getHexString());
  view.setView("side"); assert.ok(renderer.camera.position.x > orbit.target.x);
  view.setView("top"); assert.ok(renderer.camera.position.y > orbit.target.y);
  view.setView("reset"); assert.ok(renderer.camera.position.z < orbit.target.z);
  view.setView("side"); const offset=renderer.camera.position.clone().sub(orbit.target), before=orbit.target.clone(), opacity=shadow.material.opacity;
  hip=[1,2,0]; view.render(data,.1,true,false,true);
  assert.ok(orbit.target.x > before.x && orbit.target.x < 1);
  assert.ok(renderer.camera.position.clone().sub(orbit.target).distanceTo(offset)<1e-9);
  assert.ok(shadow.material.opacity < opacity); assert.equal(shadow.position.x,1);
  joints[a]={position:[0,1,0],quality:"Lost"}; view.render(data,.016,true,false,false);
  assert.equal(overlay.geometry.drawRange.count,2*avatarOverlaySegments(joints).length);
  view.setFill(false); assert.equal(fills.at(-1),false);
  let geometryDisposed=false, materialDisposed=false;
  shadow.geometry.addEventListener("dispose",()=>{geometryDisposed=true;});
  shadow.material.addEventListener("dispose",()=>{materialDisposed=true;});
  view.dispose(); assert.ok(geometryDisposed && materialDisposed && orbit.disposed && renderer.disposed && renderer.lost && renderer.domElement.removed);
});
