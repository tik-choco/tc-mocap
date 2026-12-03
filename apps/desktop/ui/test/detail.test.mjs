import test from "node:test";
import assert from "node:assert/strict";
import { createRetargeter, multiply, rotate, boneRegion } from "../retarget.js";
import { normalizePreview, HAND_BONES, headAxes } from "../view3d.js";
import { avatarRetargetData, aggregateAvatarSources, createAvatarSourceUpdater, conservativeAvatarSources } from "../avatar.js";
import { previewFixture } from "./preview-fixture.mjs";
import { createPreview } from "../preview.js";

const ID=[0,0,0,1], yaw=a=>[0,Math.sin(a/2),0,Math.cos(a/2)];
const near=(a,b,t=1e-7)=>assert.ok(Math.abs(a-b)<t,`${a} != ${b}`);
const vectorNear=(a,b,t)=>a.forEach((v,i)=>near(v,b[i],t));
const fingers=[["Thumb",1,["Metacarpal","Proximal","Distal"]],
  ...["Index","Middle","Ring","Little"].map((n,i)=>[n,5+i*4,["Proximal","Intermediate","Distal"]])];
function rig() {
  const positions={hips:[0,1,0],chest:[0,1.4,0],neck:[0,1.6,0],head:[0,1.75,0]};
  const parents={hips:null,chest:"hips",neck:"chest",head:"neck"};
  for (const [side,sign] of [["left",-1],["right",1]]) {
    for (const [part,x,y] of [["UpperArm",.25,1.5],["LowerArm",.55,1.5],["Hand",.85,1.5],["UpperLeg",.12,1],["LowerLeg",.12,.55],["Foot",.12,.1]]) positions[side+part]=[sign*x,y,0];
    Object.assign(parents,{[side+"UpperArm"]:"chest",[side+"LowerArm"]:side+"UpperArm",[side+"Hand"]:side+"LowerArm",
      [side+"UpperLeg"]:"hips",[side+"LowerLeg"]:side+"UpperLeg",[side+"Foot"]:side+"LowerLeg"});
    fingers.forEach(([finger,,parts],f)=>parts.forEach((part,i)=>{
      const name=side+finger+part;
      positions[name]=[sign*(.95+i*.04),1.5,(f-2)*.025]; parents[name]=i ? side+finger+parts[i-1] : side+"Hand";
    }));
  }
  return {positions,parents,rotations:Object.fromEntries(Object.keys(positions).map(n=>[n,ID])),rootRotation:ID};
}
function input() {
  const data=previewFixture({world:"body_floor"}), rest=rig();
  for (const [i,name] of [[5,"leftUpperArm"],[6,"rightUpperArm"],[7,"leftLowerArm"],[8,"rightLowerArm"],[9,"leftHand"],[10,"rightHand"],
    [11,"leftUpperLeg"],[12,"rightUpperLeg"],[13,"leftLowerLeg"],[14,"rightLowerLeg"],[15,"leftFoot"],[16,"rightFoot"]]) {
    data.joints[i]={position:rest.positions[name],quality:"High",mode:"MultiView"};
  }
  data.trackers=[]; return data;
}
function hand(side, curls={}) {
  const rest=rig(), sign=side === "left" ? -1 : 1, points=Array(21).fill(null);
  points[0]=rest.positions[side+"Hand"];
  for (const [finger,start,parts] of fingers) {
    points[start]=rest.positions[side+finger+parts[0]];
    let angle=0;
    for (let i=0;i<3;i++) {
      angle+=(curls[finger] || [0,0,0])[i];
      const step=[sign*.04*Math.cos(angle),-.04*Math.sin(angle),0];
      points[start+i+1]=points[start+i].map((v,j)=>v+step[j]);
    }
  }
  return {points,quality:"High",mode:"MultiView"};
}
function worlds(rest,result) {
  const out={}; const get=n=>out[n] ||= multiply(rest.parents[n] ? get(rest.parents[n]) : rest.rootRotation,result.rotations[n]);
  Object.keys(result.rotations).forEach(get); return out;
}
const withHands=(left,right=left)=>({...input(),hands:{left:hand("left",left),right:hand("right",right)}});
const fist=Object.fromEntries(fingers.map(([n])=>[n,[.6,.9,.6]]));

test("head detail overrides body face, shares 40 percent with neck and survives normalisation",()=>{
  for (const source of ["Vr","Face","Body"]) {
    const data=input(); data.head={rotation:yaw(.8),source,quality:"High",mode:"MultiView",age_ms:0};
    // Body face deliberately points elsewhere.
    data.joints[0].position=[.2,1.75,-.1];
    const rest=rig(), result=createRetargeter(rest)(avatarRetargetData(normalizePreview(data))), w=worlds(rest,result);
    vectorNear(rotate([0,0,-1],w.head),rotate([0,0,-1],yaw(.8)));
    vectorNear(rotate([0,0,-1],w.neck),rotate([0,0,-1],yaw(.32)));
    assert.equal(result.sources.head,source === "Body" ? "inferred" : "measured");
    assert.equal(result.sources.neck,result.sources.head);
  }
});
test("head-vs-chest rotation uses world orientation and each rig's facing correction",()=>{
  for (const facing of [ID,yaw(Math.PI)]) {
    const rest=rig(), data=input(), turn=yaw(-.5);
    for (const name of Object.keys(rest.positions)) { rest.positions[name]=rotate(rest.positions[name],facing); rest.rotations[name]=facing; }
    rest.rootRotation=facing;
    data.joints.forEach(j=>{if(j?.position) j.position=rotate(j.position,turn);});
    data.head={rotation:yaw(.5),source:"Face",quality:"High"};
    const result=createRetargeter(rest)(data), w=worlds(rest,result);
    vectorNear(rotate([0,0,-1],w.head),rotate([0,0,-1],yaw(.5)));
    // Neck world delta is chest -0.5 + 40% of the one-radian head difference.
    vectorNear(rotate([0,0,-1],w.neck),rotate([0,0,-1],yaw(-.1)));
  }
});
test("old head fallback remains, and malformed or lost detail never overrides it",()=>{
  const data=input(), rest=rig(), expected=createRetargeter(rest)(data).rotations.head;
  for (const head of [undefined,null,{rotation:[0,0,0,0],source:"Face",quality:"High"},
    {rotation:yaw(1),source:"Face",quality:"Lost"},{rotation:yaw(1),source:"Face",quality:"High",age_ms:1001}]) {
    vectorNear(createRetargeter(rest)({...data,head}).rotations.head,expected);
  }
});
test("provisional face depth cannot turn the head, while explicit head detail still drives it",()=>{
  for (const fill of [false,true]) {
    const rest=rig(), data=input(); data.world="provisional";
    data.joints[0].position=[1,1.9,.8];
    data.joints[3].position=[-.08,1.5,.5]; data.joints[4].position=[.08,1.9,-.5];
    const run=head=>createRetargeter(rest,{fill})(avatarRetargetData(normalizePreview({...data,head})));
    for (const head of [null,{rotation:yaw(1),quality:"Lost",source:"Face"}]) {
      const result=run(head);
      vectorNear(result.rotations.head,ID); vectorNear(result.rotations.neck,ID);
      assert.equal(result.sources.head,"idle"); assert.equal(result.sources.neck,"idle");
    }
    const result=run({rotation:yaw(.8),quality:"High",mode:"Provisional",source:"Face",age_ms:0});
    vectorNear(rotate([0,0,-1],worlds(rest,result).head),rotate([0,0,-1],yaw(.8)));
    assert.equal(result.sources.head,"inferred");
  }
});

test("head pitch and roll are preserved without an axis reflection",()=>{
  const q=multiply([Math.sin(.2),0,0,Math.cos(.2)],[0,0,Math.sin(-.15),Math.cos(-.15)]);
  const data=input(); data.head={rotation:q,source:"Face",quality:"High"};
  const rest=rig(), w=worlds(rest,createRetargeter(rest)(data));
  for(const axis of [[1,0,0],[0,1,0],[0,0,-1]]) vectorNear(rotate(axis,w.head),rotate(axis,q));
});
test("open, fist and pointing fingers drive all 30 normalized finger bones symmetrically",()=>{
  for (const curls of [{},fist,{...fist,Index:[0,0,0]}]) {
    const data=withHands(curls), before=structuredClone(data), rest=rig();
    const result=createRetargeter(rest)(avatarRetargetData(normalizePreview(data)));
    for (const [finger,,parts] of fingers) for (let i=0;i<3;i++) {
      const l=result.rotations["left"+finger+parts[i]], r=result.rotations["right"+finger+parts[i]], angle=(curls[finger] || [0,0,0])[i];
      vectorNear(l,[0,0,Math.sin(angle/2),Math.cos(angle/2)]);
      vectorNear(r,[0,0,-Math.sin(angle/2),Math.cos(angle/2)]);
      assert.equal(result.sources["left"+finger+parts[i]],"measured");
      assert.equal(boneRegion("right"+finger+parts[i]),"fingers");
    }
    assert.deepEqual(data,before);
  }
});
test("palm rotation follows palm points and rotates open fingers with it",()=>{
  const data=withHands({}), rest=rig(), turn=yaw(.7);
  for (const side of ["left","right"]) {
    const wrist=data.hands[side].points[0];
    data.hands[side].points=data.hands[side].points.map(p=>rotate(p.map((v,i)=>v-wrist[i]),turn).map((v,i)=>v+wrist[i]));
  }
  const result=createRetargeter(rest)(data), w=worlds(rest,result);
  for (const side of ["left","right"]) {
    vectorNear(rotate([0,0,-1],w[side+"Hand"]),rotate([0,0,-1],turn));
    for (const [finger,,parts] of fingers) for (const part of parts) vectorNear(result.rotations[side+finger+part],ID);
  }
});
test("finger rotations use each rig's rest directions after its facing correction",()=>{
  const data=withHands(fist), rest=rig(), facing=yaw(Math.PI);
  for (const name of Object.keys(rest.positions)) {
    rest.positions[name]=rotate(rest.positions[name],facing); rest.rotations[name]=facing;
  }
  rest.rootRotation=facing;
  const result=createRetargeter(rest)(data);
  for(const [finger,,parts] of fingers) for(let i=0;i<3;i++) {
    const angle=fist[finger][i];
    // Rest positions and world rotations must cancel the fixed facing correction together.
    vectorNear(result.rotations["left"+finger+parts[i]],[0,0,Math.sin(angle/2),Math.cos(angle/2)]);
    vectorNear(result.rotations["right"+finger+parts[i]],[0,0,-Math.sin(angle/2),Math.cos(angle/2)]);
  }
});
test("finger limits clamp hyperextension, excess curl and lateral hinge bends",()=>{
  for (const angle of [-.6,2.5]) {
    const data=withHands({Index:[angle,0,0]}), result=createRetargeter(rig())(data), q=result.rotations.leftIndexProximal;
    near(2*Math.atan2(q[2],q[3]),angle<0 ? -.12 : 1.65);
  }
  const data=withHands({}); data.hands.left.points[7]=data.hands.left.points[6].map((v,i)=>v+(i===2 ? .04 : 0));
  const q=createRetargeter(rig())(data).rotations.leftIndexIntermediate;
  near(2*Math.acos(Math.abs(q[3])),.08);
});
test("missing hand or finger points go idle and blend to rest in about 250 ms",()=>{
  const rest=rig(), retarget=createRetargeter(rest), first=retarget(withHands(fist));
  const data=withHands(fist); data.hands.left=null; data.hands.right.points[7]=null;
  const gap=retarget(data,.25);
  assert.equal(gap.sources.leftIndexProximal,"idle"); assert.equal(gap.sources.rightIndexIntermediate,"idle");
  assert.equal(gap.sources.rightIndexDistal,"idle"); assert.equal(gap.sources.rightMiddleProximal,"measured");
  near(2*Math.atan2(gap.rotations.leftIndexProximal[2],gap.rotations.leftIndexProximal[3]),.6/Math.E);
  assert.ok(Math.abs(gap.rotations.leftIndexProximal[2])<Math.abs(first.rotations.leftIndexProximal[2]));
  const missing=createRetargeter(rest)(input());
  for(const [bone,kind] of Object.entries(missing.sources)) if(boneRegion(bone)==="fingers") { assert.equal(kind,"idle"); vectorNear(missing.rotations[bone],ID); }
});
test("detail quality and prediction stay conservative, with throttled head and finger chips",()=>{
  const data=withHands({}); data.hands.left.mode="Monocular"; data.hands.right.mode="Predicted";
  const result=createRetargeter(rig())(data);
  assert.equal(result.sources.leftIndexProximal,"inferred"); assert.equal(result.sources.rightIndexProximal,"held");
  assert.equal(aggregateAvatarSources(result.sources).fingers,"inferred");
  const head={visible:true,rotation:ID,source:"Vr",mode:"MultiView"};
  assert.equal(conservativeAvatarSources({head:"measured"},[{position:[0,1,0],mode:"Monocular"}],boneRegion,head).head,"measured");
  assert.equal(conservativeAvatarSources({head:"measured"},[],boneRegion,{...head,source:"Face",mode:"Monocular"}).head,"inferred");
  const elements={head:{},fingers:{}}, update=createAvatarSourceUpdater(elements);
  update({head:"measured",leftIndexProximal:"measured"},0); assert.equal(elements.fingers.textContent,"指: 計測");
  update({head:"idle",leftIndexProximal:"idle"},249); assert.equal(elements.head.textContent,"頭: 計測");
  update({head:"idle",leftIndexProximal:"idle"},250); assert.equal(elements.fingers.textContent,"指: 待機姿勢");
});
test("optional details normalise safely and head direction geometry matches xyzw world rotation",()=>{
  const old=normalizePreview(previewFixture());
  assert.equal(old.head,null); assert.deepEqual(old.hands,{left:null,right:null}); assert.equal(old.views[0].details.length,51);
  assert.equal(old.views[0].details.filter(Boolean).length,0); assert.deepEqual(headAxes(old),[]);
  const raw=input(); raw.head={rotation:yaw(Math.PI/2),source:"Face",quality:"High",mode:"MultiView"};
  raw.hands={left:hand("left")}; raw.views[0].details=Array.from({length:52},(_,i)=>i===0 ? [10,20,.8] : i===42 ? [30,40,.9] : [NaN,2,1]);
  const data=normalizePreview(raw), axes=headAxes(data);
  assert.equal(data.views[0].details.length,51); assert.equal(data.views[0].details.filter(Boolean).length,2);
  assert.equal(data.hands.left.points.length,21); assert.equal(HAND_BONES.length,20);
  assert.equal(new Set(HAND_BONES.flat()).size,21); assert.equal(axes.length,3);
  vectorNear(axes[2].end.map((v,i)=>v-axes[2].start[i]),[-.18,0,0]);
  for(const malformed of [{head:{rotation:[NaN,0,0,1]}},{hands:{left:{points:[null,[0,Infinity,0]]}}},{views:[{details:[[]]}]}])
    assert.doesNotThrow(()=>normalizePreview(malformed));
});

test("canvas renders thin finger lines, small face/hand points and head axes; old JSON still draws",async()=>{
  async function draw(raw) {
    const elements=new Map(), calls=[], timers=new Map(); let frame;
    function make() {
      const ctx={setTransform(){},fillRect(){},strokeRect(){},beginPath(){},moveTo(){},lineTo(){},closePath(){},fillText(){},
        arc(x,y,r){calls.push({kind:"point",r});},stroke(){calls.push({kind:"line",width:this.lineWidth});},fill(){},setLineDash(){}};
      return {hidden:false,checked:false,events:{},style:{},dataset:{},textContent:"",getContext:()=>ctx,
        addEventListener(k,fn){this.events[k]=fn;},setAttribute(){},getBoundingClientRect:()=>({width:800,height:400}),append(){},remove(){}};
    }
    const element=id=>elements.get(id) || (elements.set(id,make()),elements.get(id));
    const document={hidden:false,getElementById:element,createElement:make,addEventListener(){}};
    const window={devicePixelRatio:1,addEventListener(){},requestAnimationFrame(fn){frame=fn;return 1;},cancelAnimationFrame(){}};
    const panel=createPreview({document,window,request:async path=>path.endsWith("preview") ? raw : {present:false},
      setTimer(fn){timers.set(fn.name,fn);return fn.name;},clearTimer(id){timers.delete(id);},now:()=>0});
    panel.setVisible(true); await timers.get("pollPreview")(); frame(50); panel.setVisible(false); return calls;
  }
  const old=input(), data=withHands({}); data.head={rotation:ID,source:"Face",quality:"High",mode:"MultiView"};
  data.views[0].details=Array.from({length:51},(_,i)=>[100+i,100,.9]);
  const before=await draw(old), after=await draw(data);
  assert.equal(after.filter(c=>c.kind==="point" && c.r===1.5).length,51);
  assert.equal(after.filter(c=>c.kind==="point" && c.r===2).length-before.filter(c=>c.kind==="point" && c.r===2).length,42);
  // Forty hand segments in 3D, forty in 2D, plus the three head direction axes.
  assert.equal(after.filter(c=>c.kind==="line" && c.width===1).length-before.filter(c=>c.kind==="line" && c.width===1).length,80);
  assert.equal(after.filter(c=>c.kind==="line" && c.width===2).length-before.filter(c=>c.kind==="line" && c.width===2).length,3);
});
