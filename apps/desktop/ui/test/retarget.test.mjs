import test from "node:test";
import assert from "node:assert/strict";
import { normalizePreview } from "../view3d.js";
import { avatarRetargetData, avatarWaiting } from "../avatar.js";
import { createRetargeter, multiply, rotate, RETARGET_BONES, SOURCE_KINDS, boneRegion } from "../retarget.js";

const ID = [0,0,0,1], yaw = angle => [0,Math.sin(angle/2),0,Math.cos(angle/2)];
const near = (a,b,tolerance=1e-7) => assert.ok(Math.abs(a-b)<tolerance,`${a} != ${b}`);
const vectorNear = (a,b,tolerance) => a.forEach((v,i)=>near(v,b[i],tolerance));
function restRig(rootRotation=ID) {
  const positions = { hips:[0,1,0],spine:[0,1.15,0],chest:[0,1.35,0],neck:[0,1.6,0],head:[0,1.75,0],
    leftUpperArm:[-.25,1.5,0],leftLowerArm:[-.55,1.5,0],leftHand:[-.85,1.5,0],
    rightUpperArm:[.25,1.5,0],rightLowerArm:[.55,1.5,0],rightHand:[.85,1.5,0],
    leftUpperLeg:[-.12,1,0],leftLowerLeg:[-.12,.55,0],leftFoot:[-.12,.1,0],leftToes:[-.12,.05,-.18],
    rightUpperLeg:[.12,1,0],rightLowerLeg:[.12,.55,0],rightFoot:[.12,.1,0],rightToes:[.12,.05,-.18] };
  return { positions,rootRotation,rotations:Object.fromEntries(Object.keys(positions).map(n=>[n,rootRotation])),floorY:0 };
}
function pose() {
  const points = [[0,1.75,-.12],[-.04,1.78,-.08],[.04,1.78,-.08],[-.08,1.75,0],[.08,1.75,0],
    [-.25,1.5,0],[.25,1.5,0],[-.55,1.5,0],[.55,1.5,0],[-.85,1.5,0],[.85,1.5,0],
    [-.12,1,0],[.12,1,0],[-.12,.55,0],[.12,.55,0],[-.12,.1,0],[.12,.1,0],
    [-.12,.05,-.18],[-.12,.05,-.18],[-.12,.05,.04],[.12,.05,-.18],[.12,.05,-.18],[.12,.05,.04],[-.12,.05,-.18],[.12,.05,-.18]];
  return { joints:points.map(position=>({position,quality:"High"})),trackers:[],floor_y:0 };
}
function worldRotations(rest,result) {
  const parents = { hips:null,spine:"hips",chest:"spine",neck:"chest",head:"neck" };
  for (const s of ["left","right"]) Object.assign(parents,{ [`${s}UpperArm`]:"chest",[`${s}LowerArm`]:`${s}UpperArm`,[`${s}Hand`]:`${s}LowerArm`,[`${s}UpperLeg`]:"hips",[`${s}LowerLeg`]:`${s}UpperLeg`,[`${s}Foot`]:`${s}LowerLeg`,[`${s}Toes`]:`${s}Foot` });
  const worlds = {};
  const get = name => worlds[name] ||= multiply(parents[name] ? get(parents[name]) : rest.rootRotation,result.rotations[name]);
  Object.keys(result.rotations).forEach(get); return worlds;
}
test("T-pose preserves normalized local rest with the fixed facing yaw for VRM0 and VRM1 rigs",()=>{
  for (const root of [ID,yaw(Math.PI)]) {
    const rest = restRig(root), data=pose();
    // Exact rest foot direction, including the ankle/toe height difference.
    data.trackers = ["LeftFoot","RightFoot"].map(role=>({role,rotation:ID,rotation_quality:"High"}));
    const result=createRetargeter(rest)(data);
    for (const [name,q] of Object.entries(result.rotations)) vectorNear(rotate([.2,.3,.4],q),[.2,.3,.4]);
    near(result.hipsPosition[1],1); // Rest mesh soles stay on the floor.
    assert.ok(RETARGET_BONES.includes("chest"));
  }
});
test("arms down rotate the anatomical upper arms on opposite Z axes without swapping sides",()=>{
  const data=pose(); data.joints[7].position=[-.25,1.2,0]; data.joints[9].position=[-.25,.9,0];
  data.joints[8].position=[.25,1.2,0]; data.joints[10].position=[.25,.9,0];
  const result=createRetargeter(restRig())(data);
  vectorNear(rotate([-1,0,0],result.rotations.leftUpperArm),[0,-1,0]);
  vectorNear(rotate([1,0,0],result.rotations.rightUpperArm),[0,-1,0]);
  near(result.rotations.leftUpperArm[2],Math.SQRT1_2); near(result.rotations.rightUpperArm[2],-Math.SQRT1_2);
  data.joints[8].position=[.55,1.5,0]; data.joints[10].position=[.85,1.5,0];
  const asymmetric=createRetargeter(restRig())(data);
  vectorNear(rotate([1,0,0],asymmetric.rotations.rightUpperArm),[1,0,0]);
  vectorNear(rotate([-1,0,0],asymmetric.rotations.leftUpperArm),[0,-1,0]);
});
test("knee and elbow bend planes produce the observed forward/backward segments",()=>{
  const data=pose(), rest=restRig();
  data.joints[13].position=[-.12,.65,-.25]; data.joints[15].position=[-.12,.3,0];
  data.joints[7].position=[-.5,1.3,0]; data.joints[9].position=[-.5,1.3,-.3];
  const worlds=worldRotations(rest,createRetargeter(rest)(data));
  const upper=rotate([0,-1,0],worlds.leftUpperLeg), lower=rotate([0,-1,0],worlds.leftLowerLeg);
  assert.ok(upper[2]<-.5); assert.ok(lower[2]>.5); assert.ok(upper[1]<0 && lower[1]<0);
  vectorNear(rotate([-1,0,0],worlds.leftLowerArm),[0,0,-1]);
});
test("a right turn is -90 degrees about world Y, with tracker and joint fallback agreeing",()=>{
  const data=pose(), q=yaw(-Math.PI/2);
  data.joints.forEach(j=>{ j.position=rotate(j.position,q); });
  for (const withTracker of [false,true]) {
    data.trackers=withTracker ? [{role:"Hip",rotation:q,rotation_quality:"High"}] : [];
    const result=createRetargeter(restRig())(data);
    vectorNear(rotate([0,0,-1],result.rotations.hips),[1,0,0]);
    vectorNear(rotate([-1,0,0],result.rotations.leftUpperArm),[-1,0,0]);
  }
  data.trackers=[{role:"Hip",rotation:ID,rotation_quality:"Lost"}];
  vectorNear(rotate([0,0,-1],createRetargeter(restRig())(data).rotations.hips),[1,0,0]);
});
test("missing, Lost, collinear or nonfinite joints always ease to finite rest rotations",()=>{
  const retarget=createRetargeter(restRig()), data=pose(); retarget(data);
  for (let i=0;i<60;i++) {
    const result=retarget({joints:[null,{position:[NaN,0,0],quality:"High"},{position:[0,0,0],quality:"Lost"}],trackers:[{role:"Hip",rotation:[0,0,0,0]}],floor_y:NaN},1/60);
    assert.ok(Object.values(result.rotations).flat().every(Number.isFinite)); assert.ok(result.hipsPosition.every(Number.isFinite));
  }
  const malformed=pose(); malformed.joints.forEach(j=>{j.position=[0,0,0];});
  assert.ok(Object.values(retarget(malformed).rotations).flat().every(Number.isFinite));
});
test("smoothing has the same response after equal elapsed time at 30 and 120 Hz",()=>{
  const rest=restRig(), changed=pose(); changed.joints[7].position=[-.25,1.2,0]; changed.joints[9].position=[-.25,.9,0];
  const run=hz=>{ const retarget=createRetargeter(rest); retarget(pose()); let result; for(let i=0;i<hz/2;i++) result=retarget(changed,1/hz); return result; };
  const a=run(30), b=run(120);
  for(const name of Object.keys(a.rotations)) vectorNear(a.rotations[name],b.rotations[name],1e-6);
  vectorNear(a.hipsPosition,b.hipsPosition,1e-6);
});
test("translation scales to avatar legs and respects a nonzero floor",()=>{
  const rest=restRig(), data=pose();
  data.joints.forEach(j=>{j.position=j.position.map((v,i)=>v*2+(i===1?3:0));});
  data.floor_y=3; const result=createRetargeter(rest)(data);
  near(result.scale,.5); near(result.hipsPosition[1],4);
});
test("raw +Z rest directions and corrected -Z rest directions agree after facing conversion",()=>{
  const prepared=restRig(), raw=restRig();
  for(const name of Object.keys(raw.positions)) raw.positions[name]=rotate(raw.positions[name],yaw(Math.PI));
  const a=createRetargeter(prepared)(pose()), b=createRetargeter(raw)(pose());
  vectorNear(rotate([0,0,1],b.rotations.hips),[0,0,-1]);
  vectorNear(rotate([1,0,0],b.rotations.leftUpperArm),rotate([1,0,0],a.rotations.leftUpperArm));
  delete prepared.positions.chest;
  assert.ok(Object.values(createRetargeter(prepared)(pose()).rotations).flat().every(Number.isFinite));
});
test("a Lost arm chain relaxes after the hold window instead of retaining an old bend",()=>{
  const data=pose(), rest=restRig(), retarget=createRetargeter(rest);
  data.joints[7].position=[-.45,1.3,0];data.joints[9].position=[-.45,1.3,-.3];
  retarget(data); lose(data,5,7,9);
  let result;for(let i=0;i<180;i++)result=retarget(data,1/60);
  const worlds=worldRotations(rest,result), upper=rotate([-1,0,0],worlds.leftUpperArm), lower=rotate([-1,0,0],worlds.leftLowerArm);
  assert.equal(result.sources.leftUpperArm,"idle"); assert.equal(result.sources.leftLowerArm,"idle");
  assert.ok(upper[1]<-.9 && lower[1]<-.9);
  assert.ok(lower[2]<-.2 && lower[2]>-.4);
});

function lose(data,...indices) { for (const i of indices) data.joints[i].quality="Lost"; return data; }
function upperOnly(floor=0) {
  const data=pose(); lose(data,...Array.from({length:14},(_,i)=>i+11)); data.floor_y=floor;
  data.joints.forEach(j=>{j.position=j.position.map((v,i)=>v+(i===1?floor+1:0));}); return data;
}

test("provisional-only upper body drives an arm through normalisation as inferred evidence",()=>{
  const raw=upperOnly(), rest=restRig();
  raw.world="provisional"; raw.age_ms=20; raw.provisional={joints:11,reason:"uncalibrated",camera:"Camera 0"};
  raw.joints.forEach((j,i)=>{ if(i<11) {j.quality="Degraded";j.mode="Provisional";} else j.position=null; });
  raw.joints[7].position=raw.joints[5].position.map((v,i)=>v+(i === 1 ? -.3 : 0));
  raw.joints[9].position=raw.joints[7].position.map((v,i)=>v+(i === 1 ? -.3 : 0));
  const normalized=normalizePreview(raw), data=avatarRetargetData(normalized);
  assert.equal(data.joints[5].mode,"Provisional"); assert.equal(data.joints[5].quality,"Low");
  assert.equal(avatarWaiting(normalized),false);
  const result=createRetargeter(rest)(data), worlds=worldRotations(rest,result);
  assert.equal(result.tracking,true); assert.equal(result.sources.leftUpperArm,"inferred");
  assert.equal(result.sources.leftLowerArm,"inferred");
  assert.ok(rotate([-1,0,0],worlds.leftUpperArm)[1]<-.9);
  // Raw API payloads use Degraded as well; both entry paths must accept it.
  assert.equal(createRetargeter(rest)(raw).sources.leftUpperArm,"inferred");
  raw.joints.forEach(j=>{ if(j.mode === "Provisional") j.mode="Inferred"; });
  assert.equal(createRetargeter(rest)(avatarRetargetData(normalizePreview(raw))).sources.leftUpperArm,"inferred");
});
function finiteResult(result) {
  assert.ok(Number.isFinite(result.scale)); assert.ok(result.hipsPosition.every(Number.isFinite));
  assert.equal(typeof result.tracking,"boolean");
  assert.deepEqual(Object.keys(result.sources).sort(),Object.keys(result.rotations).sort());
  for (const [name,q] of Object.entries(result.rotations)) {
    assert.ok(q.every(Number.isFinite),name); near(Math.hypot(...q),1,1e-6);
    assert.ok(SOURCE_KINDS.includes(result.sources[name]),`${name}: ${result.sources[name]}`);
  }
}
function chainEnd(rest,result,side,isLeg=false) {
  const worlds=worldRotations(rest,result), names=isLeg ? [`${side}UpperLeg`,`${side}LowerLeg`,`${side}Foot`] : [`${side}UpperArm`,`${side}LowerArm`,`${side}Hand`];
  const [upper,lower,end]=names, vector=(a,b)=>rest.positions[b].map((v,i)=>v-rest.positions[a][i]);
  const first=rotate(vector(upper,lower),worlds[upper]), second=rotate(vector(lower,end),worlds[lower]);
  return { first,second,offset:first.map((v,i)=>v+second[i]) };
}

test("source contract covers every bone and groups shoulders, toes and head",()=>{
  assert.deepEqual(SOURCE_KINDS,["measured","inferred","held","idle"]);
  for (const [name,region] of [["neck","head"],["head","head"],["hips","torso"],["upperChest","torso"],["leftShoulder","leftArm"],["rightHand","rightArm"],["leftToes","leftLeg"],["rightFoot","rightLeg"]]) assert.equal(boneRegion(name),region);
  finiteResult(createRetargeter(restRig())(pose()));
});

test("upper body only stands on a nonzero floor with idle vertical legs and measured torso",()=>{
  const rest=restRig(), result=createRetargeter(rest)(upperOnly(3)), worlds=worldRotations(rest,result);
  near(result.hipsPosition[1],4); assert.equal(result.tracking,true);
  assert.equal(result.sources.hips,"measured"); assert.equal(result.sources.chest,"measured");
  for (const side of ["left","right"]) {
    for (const part of ["UpperLeg","LowerLeg","Foot"]) assert.equal(result.sources[`${side}${part}`],"idle");
    vectorNear(rotate([0,-1,0],worlds[`${side}UpperLeg`]),[0,-1,0]);
    vectorNear(rotate([0,-1,0],worlds[`${side}LowerLeg`]),[0,-1,0]);
    const leg=chainEnd(rest,result,side,true);
    // Sole is 10 cm below the foot bone in this synthetic avatar.
    near(result.hipsPosition[1]+leg.offset[1]-.1,3,.02);
  }
});

test("upper body tilt does not tip the idle pelvis or lift an unobserved foot",()=>{
  const rest=restRig(), data=upperOnly(2), roll=[0,0,Math.sin(.2),Math.cos(.2)];
  data.joints.forEach(j=>{ j.position=rotate(j.position,roll); });
  const result=createRetargeter(rest)(data), worlds=worldRotations(rest,result);
  vectorNear(rotate([0,1,0],worlds.hips),[0,1,0]);
  assert.ok(rotate([0,1,0],worlds.chest)[0]<-.3);
  for(const side of ["left","right"]) near(result.hipsPosition[1]+chainEnd(rest,result,side,true).offset[1]-.1,2,.02);
});

test("idle standing height accounts for nonvertical avatar rest legs",()=>{
  const rest=restRig();
  for(const [side,sign] of [["left",-1],["right",1]]) {
    rest.positions[`${side}LowerLeg`][0]=sign*.2; rest.positions[`${side}Foot`][0]=sign*.3;
  }
  const result=createRetargeter(rest)(upperOnly(1));
  assert.ok(result.hipsPosition[1]>2,"standing straight is taller than the spread rest legs");
  for(const side of ["left","right"]) {
    const end=chainEnd(rest,result,side,true).offset;
    near(end[0],0); near(end[2],0); near(result.hipsPosition[1]+end[1]-.1,1,.02);
  }
});

test("clavicle and toe locals inherit their driving evidence on rigs with optional bones",()=>{
  const rest=restRig(); rest.positions.upperChest=[0,1.45,0]; rest.positions.leftShoulder=[-.1,1.5,0]; rest.positions.rightShoulder=[.1,1.5,0];
  const data=pose(); data.trackers=["LeftFoot","RightFoot"].map(role=>({role,rotation:ID,rotation_quality:"High"}));
  const result=createRetargeter(rest)(data); finiteResult(result);
  for(const name of ["leftShoulder","rightShoulder","upperChest","leftToes","rightToes"]) assert.equal(result.sources[name],"measured",name);
});

test("missing elbow uses outward and backward IK while the hand reaches the wrist",()=>{
  for (const [side,el,wr,sign] of [["left",7,9,-1],["right",8,10,1]]) {
    const rest=restRig(), data=pose(); data.joints[wr].position=[sign*.4,1.05,-.05]; lose(data,el);
    const result=createRetargeter(rest)(data), chain=chainEnd(rest,result,side);
    assert.equal(result.sources[`${side}UpperArm`],"inferred"); assert.equal(result.sources[`${side}LowerArm`],"inferred");
    assert.ok(chain.first[0]*sign>0,"elbow stays outside torso"); assert.ok(chain.first[2]>0,"elbow bends backward");
    vectorNear(chain.offset,[sign*.15,-.45,-.05],1e-6);
  }
});

test("missing knee bends forward and a missing ankle continues toward the floor",()=>{
  const rest=restRig(), data=pose(); data.joints[15].position=[-.12,.3,0]; lose(data,13);
  const result=createRetargeter(rest)(data), chain=chainEnd(rest,result,"left",true);
  assert.equal(result.sources.leftUpperLeg,"inferred"); assert.equal(result.sources.leftLowerLeg,"inferred");
  assert.ok(chain.first[2]<-.1); assert.ok(chain.second[2]>.1);
  vectorNear(chain.offset,[0,-.7,0],1e-6);
  const missingAnkle=pose(); lose(missingAnkle,15,17,18,19,23);
  const ankleResult=createRetargeter(rest)(missingAnkle), ankleChain=chainEnd(rest,ankleResult,"left",true);
  assert.equal(ankleResult.sources.leftLowerLeg,"inferred"); assert.ok(ankleChain.second[1]<-.4);
  assert.equal(ankleResult.sources.leftFoot,"inferred");
  vectorNear(rotate([0,1,0],worldRotations(rest,ankleResult).leftFoot),[0,1,0]);
});

test("missing wrist continues the forearm down with a relaxed bend",()=>{
  const rest=restRig(), data=pose(); data.joints[7].position=[-.4,1.24,0]; lose(data,9);
  const result=createRetargeter(rest)(data), chain=chainEnd(rest,result,"left");
  assert.equal(result.sources.leftUpperArm,"measured"); assert.equal(result.sources.leftLowerArm,"inferred");
  assert.ok(chain.second[1]<-.25 && chain.second[2]<0);
});

test("short gaps hold limb positions in the moving and turning body frame then expire",()=>{
  const rest=restRig(), retarget=createRetargeter(rest), data=pose();
  data.joints[7].position=[-.25,1.2,0]; data.joints[9].position=[-.25,.9,0]; retarget(data);
  const moved=structuredClone(data); lose(moved,7,9);
  moved.joints.forEach(j=>{j.position=rotate(j.position,yaw(-Math.PI/2)).map((v,i)=>v+(i===0?2:0));});
  let result; for(let i=0;i<12;i++)result=retarget(moved,1/60);
  assert.equal(result.sources.leftUpperArm,"held"); assert.equal(result.sources.leftLowerArm,"held");
  vectorNear(rotate([-1,0,0],worldRotations(rest,result).leftUpperArm),[0,-1,0],.02);
  for(let i=0;i<48;i++)result=retarget(moved,1/60);
  assert.equal(result.sources.leftUpperArm,"idle"); assert.equal(result.sources.leftLowerArm,"idle");
  assert.ok(rotate([-1,0,0],worldRotations(rest,result).leftUpperArm)[1]<-.9);
});

test("holds expire at 400 ms and never extrapolate a moving limb",()=>{
  const retarget=createRetargeter(restRig()), data=pose(); retarget(data);
  data.joints[7].position=[-.25,1.2,0]; data.joints[9].position=[-.25,.9,0]; retarget(data,.1);
  lose(data,7,9);
  let result;for(let i=0;i<4;i++)result=retarget(data,.1);
  assert.equal(result.sources.leftLowerArm,"held");
  vectorNear(rotate([-1,0,0],worldRotations(restRig(),result).leftUpperArm),[0,-1,0],.002);
  result=retarget(data,.001); assert.equal(result.sources.leftUpperArm,"idle");
});

test("learned forearm rejects stretched and collapsed distal measurements",()=>{
  for(const badWrist of [[-5,1.5,0],[-.551,1.5,0]]) {
    const retarget=createRetargeter(restRig()); for(let i=0;i<20;i++)retarget(pose());
    const data=pose(); data.joints[9].position=badWrist;
    const result=retarget(data);
    assert.equal(result.sources.leftLowerArm,"inferred"); assert.equal(result.sources.leftHand,"inferred");
    assert.ok(rotate([-1,0,0],worldRotations(restRig(),result).leftLowerArm)[0]<-.9);
  }
});

test("bounded length medians resist isolated outliers and reset at a changed floor",()=>{
  const rest=restRig(), retarget=createRetargeter(rest);
  for(let i=0;i<160;i++)retarget(pose());
  const stretched=pose(); stretched.joints[9].position=[-1.25,1.5,0];
  assert.equal(retarget(stretched).sources.leftLowerArm,"inferred");
  const shifted=structuredClone(stretched); shifted.floor_y=2;
  shifted.joints.forEach(j=>{ j.position[1]+=2; });
  assert.equal(retarget(shifted).sources.leftLowerArm,"measured");
  const bodyOutlier=pose(); bodyOutlier.joints[5].position[1]+=2; bodyOutlier.joints[6].position[1]+=2;
  const other=createRetargeter(rest); for(let i=0;i<20;i++)other(pose());
  assert.notEqual(other(bodyOutlier).sources.chest,"measured");
});

test("IK clamps unreachable and coincident targets without changing the input",()=>{
  for(const wrist of [[-5,1.5,0],[-.25,1.5,0]]) {
    const data=pose(); data.joints[9].position=wrist; lose(data,7);
    const before=structuredClone(data), result=createRetargeter(restRig())(data);
    finiteResult(result); assert.equal(result.sources.leftLowerArm,"inferred"); assert.deepEqual(data,before);
    const end=chainEnd(restRig(),result,"left").offset;
    assert.ok(Math.hypot(...end)<=.60001);
  }
});

test("fill false never holds or infers, and missing chains use idle",()=>{
  const retarget=createRetargeter(restRig(),{fill:false}); retarget(pose());
  const data=lose(pose(),7,9,13,15,0,3,4,17,18,19,23), result=retarget(data);
  assert.equal(result.sources.leftUpperArm,"idle"); assert.equal(result.sources.leftLowerArm,"idle");
  for(const source of Object.values(result.sources)) assert.ok(source==="idle" || source==="measured");
  finiteResult(result);
});

test("single shoulder or hip is mirrored and missing face points degrade honestly",()=>{
  for(const missing of [5,6,11,12]) {
    const result=createRetargeter(restRig())(lose(pose(),missing)); assert.equal(result.tracking,true);
    finiteResult(result); assert.ok(Object.values(result.sources).includes("inferred"));
  }
  const noseOnly=createRetargeter(restRig())(lose(pose(),3,4));
  assert.equal(noseOnly.sources.head,"inferred"); assert.equal(noseOnly.sources.neck,"inferred");
  const earsOnly=createRetargeter(restRig())(lose(pose(),0)); assert.equal(earsOnly.sources.head,"inferred");
  const noFace=createRetargeter(restRig())(lose(pose(),0,3,4)); assert.equal(noFace.sources.neck,"idle"); assert.equal(noFace.sources.head,"idle");
});

test("stale data goes idle, keeps horizontal position and yaw and stands at avatar height",()=>{
  const rest=restRig(), retarget=createRetargeter(rest), data=pose();
  data.joints.forEach(j=>{j.position=rotate(j.position,yaw(-Math.PI/2)).map((v,i)=>v+(i===0?2:0));});
  const before=retarget(data); let result;
  for(let i=0;i<180;i++) result=retarget({joints:[],trackers:[],floor_y:3},1/60);
  finiteResult(result); assert.equal(result.tracking,false); assert.ok(Object.values(result.sources).every(s=>s==="idle"));
  near(result.hipsPosition[0],before.hipsPosition[0]); near(result.hipsPosition[2],before.hipsPosition[2]); near(result.hipsPosition[1],4,.001);
  vectorNear(rotate([0,0,-1],result.rotations.hips),[1,0,0],1e-6);
});

test("slow transitions to and from inferred or idle remain frame-rate independent",()=>{
  for(const fill of [true,false]) {
    const run=hz=>{
      const retarget=createRetargeter(restRig(),{fill}); retarget(pose());
      const gap=upperOnly(); lose(gap,7,9); let result;
      for(let i=0;i<hz;i++)result=retarget(gap,1/hz);
      const idle=result;
      for(let i=0;i<hz/2;i++)result=retarget(pose(),1/hz);
      return [idle,result];
    };
    const a=run(30),b=run(120);
    for(let i=0;i<2;i++) {
      for(const name of Object.keys(a[i].rotations)) vectorNear(a[i].rotations[name],b[i].rotations[name],.003);
      vectorNear(a[i].hipsPosition,b[i].hipsPosition,.003);
    }
  }
});

test("250 ms interpolation has equal response at 30 and 120 Hz without a hold boundary",()=>{
  for(const fill of [false,true]) {
    const run=hz=>{
      const retarget=createRetargeter(restRig(),{fill}); retarget(pose());
      const data=pose(); data.joints[9].position=[-.4,1.05,-.05]; lose(data,7);
      let result; for(let i=0;i<hz/2;i++)result=retarget(data,1/hz);
      const gap=result;
      for(let i=0;i<hz/2;i++)result=retarget(pose(),1/hz);
      return [gap,result];
    };
    const a=run(30),b=run(120);
    for(let i=0;i<2;i++) for(const name of Object.keys(a[i].rotations)) vectorNear(a[i].rotations[name],b[i].rotations[name],1e-6);
  }
});

test("500 deterministic garbage frames remain finite with bounded-source output",()=>{
  let seed=98765; const random=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/2**32;};
  for(const fill of [true,false]) {
    const retarget=createRetargeter(restRig(),{fill});
    for(let f=0;f<500;f++) {
      const data=pose();
      for(let i=0;i<25;i++) switch(Math.floor(random()*9)) {
        case 0:data.joints[i]=null;break;
        case 1:data.joints[i].position=null;break;
        case 2:data.joints[i].position=[NaN,Infinity,1e300];break;
        case 3:data.joints[i].position=[1e5,-1e5,1e5];break;
        case 4:data.joints[i].position=[0,0,0];break;
        case 5:data.joints[i].quality="Lost";break;
        case 6:data.joints[i].position=[1,2];break;
        case 7:data.joints[i].position=Array(3);break;
      }
      data.floor_y=[0,3,null,NaN,Infinity,1e300][Math.floor(random()*6)];
      data.trackers=[null,{role:"Hip",rotation:[NaN,0,0,1]},{role:"LeftFoot",rotation:[0,0,0,0]}];
      if(f%31===0)data.joints=[];
      if(f%17===0)data.trackers={};
      finiteResult(retarget(data,[1/30,1/120,NaN,Infinity,-1,1e300][Math.floor(random()*6)]));
    }
  }
  for(const rest of [null,{}, {positions:{hips:[NaN,0,0]}}, {positions:{hips:[0,1,0]},parents:{hips:"hips"}}]) finiteResult(createRetargeter(rest)(null));
});
