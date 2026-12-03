/** Pure retargeting. All positions are metres, quaternions are [x,y,z,w]. */
const ID = [0, 0, 0, 1], UP = [0, 1, 0];
const valid = (v, n = 3) => Array.isArray(v) && v.length === n && Array.from(v).every(x => Number.isFinite(x) && Math.abs(x) < 1e6);
const add = (a, b) => a.map((x, i) => x + b[i]);
const sub = (a, b) => a.map((x, i) => x - b[i]);
const scale = (a, k) => a.map(x => x * k);
const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);
const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
const unit = a => { const n = a && Math.hypot(...a); return n > 1e-8 ? scale(a, 1/n) : null; };
const mid = (a, b) => a && b ? scale(add(a, b), .5) : null;
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));
const inverse = q => [-q[0], -q[1], -q[2], q[3]];
const quat = q => valid(q, 4) && Math.hypot(...q) > 1e-8 ? scale(q, 1 / Math.hypot(...q)) : ID.slice();
export function multiply(a, b) {
  const [x,y,z,w] = a, [i,j,k,l] = b;
  return quat([w*i+x*l+y*k-z*j, w*j-x*k+y*l+z*i, w*k+x*j-y*i+z*l, w*l-x*i-y*j-z*k]);
}
export function rotate(v, q) {
  const t = scale(cross(q.slice(0,3), v), 2);
  return add(v, add(scale(t, q[3]), cross(q.slice(0,3), t)));
}
function axisAngle(axis, angle) { return [...scale(axis, Math.sin(angle/2)), Math.cos(angle/2)]; }
function swing(a, b) {
  a = unit(a); b = unit(b); if (!a || !b) return ID.slice();
  const d = clamp(dot(a,b), -1, 1);
  if (d < -.999999) return axisAngle(unit(cross(a, Math.abs(a[0]) < .8 ? [1,0,0] : UP)), Math.PI);
  return quat([...cross(a,b), 1+d]);
}
/** Shortest-arc, frame-rate independent interpolation. */
export function slerp(a, b, t) {
  a = quat(a); b = quat(b); let d = dot(a,b);
  if (d < 0) { b = scale(b,-1); d = -d; }
  if (d > 1-1e-10) return quat(add(scale(a,1-t), scale(b,t)));
  const angle = Math.acos(clamp(d,-1,1)), s = Math.sin(angle);
  return quat(add(scale(a,Math.sin((1-t)*angle)/s), scale(b,Math.sin(t*angle)/s)));
}
// Align up first, then right. This also rejects near-collinear body lines.
function bodyFrame(right, up) {
  const y = unit(up), x = y && unit(sub(right, scale(y,dot(right,y))));
  if (!x || !y) return null;
  const q = swing(UP,y), a = rotate([1,0,0],q);
  return multiply(axisAngle(y, Math.atan2(dot(y,cross(a,x)),dot(a,x))),q);
}
const PARENTS = { hips:null, spine:"hips", chest:"spine", upperChest:"chest", neck:"upperChest", head:"neck",
  leftShoulder:"upperChest", rightShoulder:"upperChest" };
for (const side of ["left","right"]) Object.assign(PARENTS, {
  [`${side}UpperArm`]:`${side}Shoulder`, [`${side}LowerArm`]:`${side}UpperArm`, [`${side}Hand`]:`${side}LowerArm`,
  [`${side}UpperLeg`]:"hips", [`${side}LowerLeg`]:`${side}UpperLeg`, [`${side}Foot`]:`${side}LowerLeg`, [`${side}Toes`]:`${side}Foot`,
});
const FINGERS = Object.freeze([
  ["Thumb",1,["Metacarpal","Proximal","Distal"]],
  ...["Index","Middle","Ring","Little"].map((name,i)=>[name,5+i*4,["Proximal","Intermediate","Distal"]]),
]);
for (const side of ["left","right"]) for (const [finger,,parts] of FINGERS) parts.forEach((part,i)=>{
  PARENTS[`${side}${finger}${part}`]=i ? `${side}${finger}${parts[i-1]}` : `${side}Hand`;
});
export const RETARGET_BONES = Object.freeze(Object.keys(PARENTS));
export const SOURCE_KINDS = Object.freeze(["measured", "inferred", "held", "idle"]);
/** UI region for a normalized humanoid bone. */
export function boneRegion(name) {
  if (name === "head" || name === "neck") return "head";
  if (/^(left|right)(Thumb|Index|Middle|Ring|Little)/.test(name)) return "fingers";
  for (const side of ["left", "right"]) {
    if (typeof name === "string" && name.startsWith(side)) return `${side}${/Leg|Foot|Toes/.test(name) ? "Leg" : "Arm"}`;
  }
  return "torso";
}
const qualityOK = j => j && j.visible !== false && (j.quality === "High" || j.quality === "Low" || j.quality === "Degraded");
const detailKind = item => item.mode === "Predicted" ? "held" : ["Monocular","Inferred","Provisional"].includes(item.mode) ? "inferred" : "measured";
function palmFrame(points) {
  return points[0] && points[5] && points[9] && points[17]
    ? bodyFrame(sub(points[5],points[17]),sub(points[9],points[0])) : null;
}
const joint = (data, i) => { const j = data?.joints?.[i]; return qualityOK(j) && valid(j.position) ? j.position : null; };
function tracker(data, role) {
  const t = Array.isArray(data?.trackers) ? data.trackers.find(t => t?.role === role) : null;
  return t && t.rotationVisible !== false && t.rotation_quality !== "Lost" && valid(t.rotation,4) && Math.hypot(...t.rotation) > 1e-8 ? quat(t.rotation) : null;
}
function median(values) { const sorted = values.slice().sort((a,b)=>a-b), m = Math.floor(sorted.length/2); return sorted.length % 2 ? sorted[m] : (sorted[m-1]+sorted[m])/2; }
const distance = (a,b) => a && b ? Math.hypot(...sub(a,b)) : 0;
const SIDES = [["left",5,7,9,11,13,15,19,[17,18,23]], ["right",6,8,10,12,14,16,22,[20,21,24]]];
const combine = sources => sources.includes("inferred") ? "inferred" : sources.includes("held") ? "held" : "measured";
const slowSource = source => source === "idle" || source === "inferred";
function append(buffer, value) { buffer.push(value); if (buffer.length > 120) buffer.shift(); }
function yawOnly(q) {
  const forward = rotate([0,0,-1],q);
  return axisAngle(UP,Math.atan2(-forward[0],-forward[2]));
}
// Intersection of two spheres; an unreachable target is clamped along its ray.
function twoBone(start, end, a, b, pole) {
  const ray = sub(end,start), direction = unit(ray) || [0,-1,0];
  const length = clamp(Math.hypot(...ray),Math.abs(a-b)+1e-5,a+b-1e-5);
  const along = (a*a-b*b+length*length)/(2*length);
  const perpendicular = unit(sub(pole,scale(direction,dot(pole,direction))))
    || unit(cross(direction,Math.abs(direction[0]) < .8 ? [1,0,0] : UP));
  return { hinge:add(start,add(scale(direction,along),scale(perpendicular,Math.sqrt(Math.max(0,a*a-along*along))))),
    end:add(start,scale(direction,length)) };
}

/**
 * Rest data: positions, rotations (world), localRotations, parents, rootRotation;
 * optional directions supplies world-space leaf finger directions.
 * Gather after VRM0 correction and the avatar's fixed 180-degree facing yaw.
 * Filling is display-only; bounded sample history stays in this closure.
 */
export function createRetargeter(rest = {}, options = {}) {
  rest ||= {}; options ||= {};
  const fill = options.fill !== false;
  const positions = Object.fromEntries(RETARGET_BONES.filter(n=>valid(rest.positions?.[n])).map(n=>[n,rest.positions[n].slice()]));
  const names = Object.keys(positions);
  const parent = n => {
    if (rest.parents && Object.hasOwn(rest.parents,n)) return names.includes(rest.parents[n]) ? rest.parents[n] : null;
    let p = PARENTS[n]; while (p && !names.includes(p)) p = PARENTS[p]; return p;
  };
  const rootQ = quat(rest.rootRotation), worldRest = n => quat(rest.rotations?.[n] || rootQ);
  const localRest = n => quat(rest.localRotations?.[n] || multiply(inverse(parent(n) ? worldRest(parent(n)) : rootQ),worldRest(n)));
  const restHip = positions.hips || [0,1,0];
  const shoulderRest = mid(positions.leftUpperArm,positions.rightUpperArm) || positions.neck || add(restHip,UP);
  const restFrame = bodyFrame(sub(positions.rightUpperLeg || [1,1,0],positions.leftUpperLeg || [-1,1,0]),sub(shoulderRest,restHip)) || ID;
  const restLength = (a,b,fallback) => distance(positions[a],positions[b]) || fallback;
  const avatarLeg = median(["left","right"].map(s=>restLength(`${s}UpperLeg`,`${s}LowerLeg`,.45)+restLength(`${s}LowerLeg`,`${s}Foot`,.45)));
  const footY = Number.isFinite(rest.floorY) && Math.abs(rest.floorY)<1e6 ? rest.floorY : Math.min(...[positions.leftFoot,positions.rightFoot].filter(Boolean).map(p=>p[1]), restHip[1]);
  const soleOffset = median(["left","right"].map(s=>restHip[1]-(positions[`${s}UpperLeg`]?.[1] ?? restHip[1])+(positions[`${s}Foot`]?.[1] ?? footY)-footY));
  const standingHeight = avatarLeg+soleOffset;
  const defaults = {
    upperArm:median(["left","right"].map(s=>restLength(`${s}UpperArm`,`${s}LowerArm`,.3))),
    forearm:median(["left","right"].map(s=>restLength(`${s}LowerArm`,`${s}Hand`,.3))),
    thigh:median(["left","right"].map(s=>restLength(`${s}UpperLeg`,`${s}LowerLeg`,.45))),
    shin:median(["left","right"].map(s=>restLength(`${s}LowerLeg`,`${s}Foot`,.45))),
    torso:distance(shoulderRest,restHip) || .5,
    shoulderWidth:restLength("leftUpperArm","rightUpperArm",.5), hipWidth:restLength("leftUpperLeg","rightUpperLeg",.24),
  };
  const relaxed = {};
  for (const [side] of SIDES) {
    const sign=side==="left" ? -1 : 1;
    relaxed[`${side}UpperArm`]=unit([sign*.30,-.95,-.08]);
    relaxed[`${side}LowerArm`]=unit([sign*.28,-.91,-.31]);
    relaxed[`${side}Hand`]=relaxed[`${side}LowerArm`];
    relaxed[`${side}UpperLeg`]=relaxed[`${side}LowerLeg`]=[0,-1,0];
  }
  const buffers=Object.fromEntries(Object.keys(defaults).map(n=>[n,[]]));
  const subjectLengths=[], ankleClearances=[], history=Array(25).fill(null), transitions={};
  let previous=null, previousPosition=null, previousFloor=null, ratio=1;
  let lastBody=ID, lastYaw=ID, lastHip=null, bodyAge=Infinity, previousSources={};
  let previousHeightSource=null, heightTransition=0;
  return function retarget(data, dt = 1/60) {
    const elapsed=Number.isFinite(dt) ? Math.max(0,dt) : 0;
    const floor=Number.isFinite(data?.floor_y) && Math.abs(data.floor_y)<1e6 ? data.floor_y : 0;
    if (previousFloor!==floor) {
      Object.values(buffers).forEach(b=>{b.length=0;}); subjectLengths.length=0; ankleClearances.length=0;
      history.fill(null); bodyAge=Infinity; lastHip=null; previousFloor=floor; ratio=1;
    }
    const stale=!Array.isArray(data?.joints) || data.joints.length===0;
    const points=Array.from({length:25},(_,i)=>stale ? null : joint(data,i));
    const kinds=points.map((p,i)=>p ? ["Provisional", "Inferred"].includes(data.joints[i]?.mode) ? "inferred" : "measured" : null);
    const lengthOf=key=>Math.max(.001,buffers[key].length>=15 ? median(buffers[key]) : defaults[key]/ratio);
    const reject=(a,b,key)=>{
      const samples=buffers[key], length=distance(points[a],points[b]);
      if (points[a] && points[b] && samples.length>=15 && (length<.5*median(samples) || length>1.6*median(samples))) {
        points[b]=null; kinds[b]=null;
      }
    };
    // Reject proximal outliers before they can teach distal segment lengths.
    reject(5,6,"shoulderWidth"); reject(11,12,"hipWidth");
    const torsoLength=distance(mid(points[11],points[12]),mid(points[5],points[6]));
    if (torsoLength && buffers.torso.length>=15 && (torsoLength<.5*median(buffers.torso) || torsoLength>1.6*median(buffers.torso))) {
      points[5]=points[6]=null; kinds[5]=kinds[6]=null;
    }
    for (const [,sh,el,wr,h,k,a] of SIDES) {
      reject(sh,el,"upperArm"); reject(el,wr,"forearm"); reject(h,k,"thigh"); reject(k,a,"shin");
    }
    const sample=(key,a,b)=>{ const length=distance(a,b); if (length>.02 && length<3) append(buffers[key],length); };
    sample("shoulderWidth",points[5],points[6]); sample("hipWidth",points[11],points[12]);
    sample("torso",mid(points[11],points[12]),mid(points[5],points[6]));
    for (const [,sh,el,wr,h,k,a] of SIDES) {
      for (const [key,i,j] of [["upperArm",sh,el],["forearm",el,wr],["thigh",h,k],["shin",k,a]]) sample(key,points[i],points[j]);
      if (points[h] && points[k] && points[a]) {
        const length=distance(points[h],points[k])+distance(points[k],points[a]);
        if (length>.15 && length<3) append(subjectLengths,length);
      }
    }
    ratio=clamp(avatarLeg/(subjectLengths.length ? median(subjectLengths) : avatarLeg),.2,5);
    const set=(i,p,kind="inferred")=>{ if (!points[i] && valid(p)) { points[i]=p; kinds[i]=kind; } };
    const source=(...indices)=>combine(indices.map(i=>kinds[i]));
    const completePairs=()=>{
      const right=unit(points[5] && points[6] ? sub(points[6],points[5])
        : points[11] && points[12] ? sub(points[12],points[11]) : rotate([1,0,0],lastYaw)) || [1,0,0];
      for (const [l,r,key] of [[5,6,"shoulderWidth"],[11,12,"hipWidth"]]) {
        if (points[l] && !points[r]) set(r,add(points[l],scale(right,lengthOf(key))));
        else if (points[r] && !points[l]) set(l,sub(points[r],scale(right,lengthOf(key))));
      }
      const shoulders=mid(points[5],points[6]), ears=mid(points[3],points[4]);
      if (shoulders && !points[11] && !points[12]) {
        const up=ears && unit(sub(ears,shoulders)) || UP;
        const centre=sub(shoulders,scale(up,lengthOf("torso")));
        set(11,sub(centre,scale(right,lengthOf("hipWidth")/2)));
        set(12,add(centre,scale(right,lengthOf("hipWidth")/2)));
      }
    };
    if (fill && !stale) completePairs();
    let hip=mid(points[11],points[12]), shoulders=mid(points[5],points[6]);
    const hipTracker=stale ? null : tracker(data,"Hip");
    const frame=hip && shoulders ? bodyFrame(sub(points[12],points[11]),sub(shoulders,hip)) : null;
    // Shoulders measure body yaw even when hip position is reconstructed.
    let bodySource=hipTracker || frame && kinds[5]==="measured" && kinds[6]==="measured" ? "measured" : frame ? source(5,6,11,12) : "idle";
    let body=hipTracker || frame;
    if (body) { lastBody=body; lastYaw=yawOnly(body); bodyAge=0; }
    else {
      bodyAge=Math.min(1,bodyAge+elapsed);
      if (fill && !stale && bodyAge<=.4+1e-9) { body=lastBody; bodySource="held"; }
      else { body=lastYaw; bodySource="idle"; }
    }
    const tracking=bodySource!=="idle", origin=hip || lastHip;
    // Only accepted measurements refresh history; inference cannot prolong a hold.
    for (let i=0;i<25;i++) {
      const old=history[i]; if (old) old.age=Math.min(1,old.age+elapsed);
      if (kinds[i]==="measured") history[i]={position:points[i].slice(),local:origin ? rotate(sub(points[i],origin),inverse(body)) : null,age:0};
    }
    if (fill && !stale) {
      const inferLimbs=()=>{
        for (const [side,sh,el,wr,h,k,a] of SIDES) {
          for (const [start,hinge,end,first,second,pole,isLeg] of [
            [sh,el,wr,"upperArm","forearm",[side==="left"?-1:1,-.3,.8],false],
            [h,k,a,"thigh","shin",[0,0,-1],true],
          ]) {
            if (points[start] && !points[hinge] && points[end]) {
              const ik=twoBone(points[start],points[end],lengthOf(first),lengthOf(second),rotate(pole,body));
              set(hinge,ik.hinge);
              if (distance(ik.end,points[end])>1e-6) { points[end]=ik.end; kinds[end]="inferred"; }
            } else if (points[start] && points[hinge] && !points[end]) {
              const upper=unit(sub(points[hinge],points[start])) || [0,-1,0];
              const down=isLeg ? unit(add(scale(upper,.2),[0,-1,0])) : unit(add(upper,rotate([0,-.22,-.08],body)));
              set(end,add(points[hinge],scale(down || [0,-1,0],lengthOf(second))));
            }
          }
        }
      };
      // Prefer current-endpoint IK over holding a previously observed hinge.
      inferLimbs();
      for (let i=0;i<25;i++) {
        const old=history[i];
        if (!points[i] && old && old.age<=.4+1e-9) set(i,old.local && origin ? add(origin,rotate(old.local,body)) : old.position.slice(),"held");
      }
      completePairs(); inferLimbs(); hip=mid(points[11],points[12]); shoulders=mid(points[5],points[6]);
    }
    if (hip && tracking) lastHip=hip.slice();
    const j=i=>points[i], conversion=multiply(body,inverse(restFrame));
    const activeLeg=tracking && SIDES.some(([, , , ,h,k,a])=>j(h) && j(k) && j(a));
    const targets={}, sources=Object.fromEntries(names.map(n=>[n,"idle"]));
    const target=(name,q,kind)=>{ targets[name]=q; if (names.includes(name)) sources[name]=kind; };
    // Unobserved legs stand under a level pelvis; torso tilt still drives the spine.
    target("hips",multiply(activeLeg ? conversion : multiply(lastYaw,inverse(restFrame)),worldRest("hips")),bodySource);
    const aim = (name, restDirection, observed, kind, secondaryRest = null, secondaryObserved = null) => {
      if (!restDirection || !observed || !unit(restDirection) || !unit(observed)) return;
      let delta = multiply(swing(rotate(restDirection,conversion),observed),conversion);
      if (secondaryRest && secondaryObserved) {
        const axis = unit(observed), a0 = rotate(secondaryRest,delta);
        const a = unit(sub(a0,scale(axis,dot(a0,axis)))), b = unit(sub(secondaryObserved,scale(axis,dot(secondaryObserved,axis))));
        // A nearly straight hinge has no twist evidence.
        if (a && b && Math.hypot(...cross(unit(observed),unit(secondaryObserved))) > .08)
          delta = multiply(axisAngle(axis,Math.atan2(dot(axis,cross(a,b)),dot(a,b))),delta);
      }
      target(name,multiply(delta,worldRest(name)),kind);
    };
    if (tracking && hip && shoulders) {
      const torsoFrame = bodyFrame(sub(j(6),j(5)),sub(shoulders,hip));
      for (const name of ["spine","chest","upperChest"]) if (positions[name] && torsoFrame) target(name,multiply(multiply(torsoFrame,inverse(restFrame)),worldRest(name)),bodySource);
    }
    const ears = mid(j(3),j(4)), restUp = sub(positions.head || add(shoulderRest,UP),shoulderRest);
    const headPoint=ears || (fill ? j(0) : null);
    const provisional = data?.world === "provisional";
    if (!provisional && tracking && headPoint && shoulders) {
      const headSource=ears ? source(3,4,5,6) : "inferred";
      aim("neck",restUp,sub(headPoint,shoulders),headSource);
      if (!ears || !j(0)) aim("head",restUp,sub(headPoint,shoulders),fill ? "inferred" : headSource);
    }
    if (!provisional && tracking && ears && j(0)) {
      const face = unit(rotate(sub(j(0),ears),inverse(body)));
      if (face) {
        const yaw = clamp(Math.atan2(-face[0],-face[2]),-1.1,1.1), pitch = clamp(Math.atan2(face[1],Math.hypot(face[0],face[2])),-.7,.7);
        target("head",multiply(multiply(body,multiply(axisAngle(UP,yaw),axisAngle([1,0,0],pitch))),multiply(inverse(restFrame),worldRest("head"))),source(0,3,4));
      }
    }
    const head = data?.head;
    if (!stale && qualityOK(head) && valid(head.rotation,4) && Math.hypot(...head.rotation)>1e-8
      && ["Vr","Face","Body"].includes(head.source) && !(head.age_ms>1000)) {
      const headQ=quat(head.rotation), chestName=["upperChest","chest","spine","hips"].find(n=>targets[n]);
      const chest=chestName ? multiply(targets[chestName],inverse(worldRest(chestName))) : conversion;
      const wanted=multiply(headQ,inverse(restFrame));
      const kind=head.source === "Body" || provisional ? "inferred" : "measured";
      target("neck",multiply(slerp(chest,wanted,.4),worldRest("neck")),kind);
      target("head",multiply(wanted,worldRest("head")),kind);
    }
    for (const [side,sh,el,wr,h,k,a,heel,toes] of SIDES) {
      // Fixed clavicle/toe locals inherit the evidence that drives their parent frame.
      if (tracking && kinds[sh] && names.includes(`${side}Shoulder`)) sources[`${side}Shoulder`]=combine([bodySource,kinds[sh]]);
      for (const [upper,lower,end,i0,i1,i2,isLeg] of [[`${side}UpperArm`,`${side}LowerArm`,`${side}Hand`,sh,el,wr,false],[`${side}UpperLeg`,`${side}LowerLeg`,`${side}Foot`,h,k,a,true]]) {
        for (const [name,from,to] of [[upper,upper,lower],[lower,lower,end]]) {
          if (positions[from] && positions[to]) aim(name,sub(positions[to],positions[from]),rotate(relaxed[name],isLeg ? lastYaw : body),"idle");
        }
        if (!isLeg && positions[lower] && positions[end]) aim(end,sub(positions[end],positions[lower]),rotate(relaxed[end],body),"idle");
        if (tracking && positions[upper] && positions[lower] && j(i0) && j(i1)) {
          const direction = sub(j(i1),j(i0)), bend = j(i2) && sub(j(i2),j(i1));
          aim(upper,sub(positions[lower],positions[upper]),direction,source(i0,i1),rotate([0,0,isLeg?1:-1],restFrame),bend);
        }
        if (tracking && positions[lower] && positions[end] && j(i0) && j(i1) && j(i2)) aim(lower,sub(positions[end],positions[lower]),sub(j(i2),j(i1)),source(i0,i1,i2));
        if (tracking && !isLeg && positions[lower] && positions[end] && j(i0) && j(i1) && j(i2)) aim(end,sub(positions[end],positions[lower]),sub(j(i2),j(i1)),source(i0,i1,i2));
      }
      const foot = `${side}Foot`, fq = stale ? null : tracker(data,side === "left" ? "LeftFoot" : "RightFoot");
      target(foot,multiply(multiply(lastYaw,inverse(restFrame)),worldRest(foot)),"idle");
      if (tracking && fq && positions[foot]) target(foot,multiply(multiply(fq,inverse(restFrame)),worldRest(foot)),"measured");
      else if (tracking && positions[foot] && j(h) && j(k) && j(a)) {
        const tips = toes.map(j).filter(Boolean), tip = tips.length ? scale(tips.reduce(add,[0,0,0]),1/tips.length) : null;
        if (tip && j(heel)) aim(foot,positions[`${side}Toes`] ? sub(positions[`${side}Toes`],positions[foot]) : rotate([0,0,-1],restFrame),sub(tip,j(heel)),combine([source(heel),...toes.filter(i=>j(i)).map(i=>kinds[i])]));
        else if (fill) target(foot,multiply(multiply(lastYaw,inverse(restFrame)),worldRest(foot)),"inferred");
      }
      if (names.includes(`${side}Toes`)) sources[`${side}Toes`]=sources[foot] || "idle";
    }
    for (const [side] of SIDES) {
      const hand=data?.hands?.[side];
      if (stale || !qualityOK(hand)) continue;
      const observed=Array.from({length:21},(_,i)=>valid(hand.points?.[i]) ? hand.points[i] : null);
      const restPoints=Array(21).fill(null); restPoints[0]=positions[`${side}Hand`];
      for (const [finger,start,parts] of FINGERS) parts.forEach((part,i)=>{ restPoints[start+i]=positions[`${side}${finger}${part}`]; });
      const rp=palmFrame(restPoints), op=palmFrame(observed);
      if (!rp || !op) continue;
      const palmDelta=multiply(op,inverse(rp)), kind=detailKind(hand);
      target(`${side}Hand`,multiply(palmDelta,worldRest(`${side}Hand`)),kind);
      // Curl is positive into the palm on both anatomical sides.
      const normal=rotate([0,0,side === "left" ? -1 : 1],rp);
      for (const [finger,start,parts] of FINGERS) {
        let delta=palmDelta;
        for (let i=0;i<parts.length;i++) {
          const name=`${side}${finger}${parts[i]}`, next=`${side}${finger}${parts[i+1]}`;
          if (!positions[name] || !observed[start+i] || !observed[start+i+1]) break;
          // Leaf bones have no humanoid tip; reuse their own preceding rest segment.
          const restDir=unit(i<2 && positions[next] ? sub(positions[next],positions[name])
            : valid(rest.directions?.[name]) ? rest.directions[name] : sub(positions[name],positions[`${side}${finger}${parts[i-1]}`] || restPoints[0]));
          const direction=unit(sub(observed[start+i+1],observed[start+i]));
          if (!restDir || !direction) break;
          const inward=unit(sub(normal,scale(restDir,dot(normal,restDir))));
          if (!inward) break;
          const across=unit(cross(restDir,inward)), local=rotate(direction,inverse(delta));
          const flex=clamp(Math.atan2(dot(local,inward),dot(local,restDir)),-.12,finger === "Thumb" ? 1.3 : i === 1 ? 1.9 : 1.65);
          const spread=clamp(Math.atan2(dot(local,across),Math.hypot(dot(local,restDir),dot(local,inward))),
            -(finger === "Thumb" ? .65 : i === 0 ? .35 : .08),finger === "Thumb" ? .65 : i === 0 ? .35 : .08);
          const limited=add(scale(add(scale(restDir,Math.cos(flex)),scale(inward,Math.sin(flex))),Math.cos(spread)),scale(across,Math.sin(spread)));
          delta=multiply(delta,swing(restDir,limited));
          target(name,multiply(delta,worldRest(name)),kind);
        }
      }
    }
    if (stale) { history.fill(null); bodyAge=Infinity; }
    const ankles = [15,16].filter(i=>kinds[i]==="measured").map(j);
    if (ankles.length) {
      const clearance = Math.min(...ankles.map(p=>p[1]-floor));
      if (clearance >= -.05 && clearance <= .25) append(ankleClearances,Math.max(0,clearance));
    }
    // The low ankle height estimates sole clearance; do not pin raised feet every frame.
    const sortedClearance = ankleClearances.slice().sort((a,b)=>a-b);
    const clearance = sortedClearance.length ? sortedClearance[Math.floor((sortedClearance.length-1)*.1)] : soleOffset/ratio;
    const heightSource=activeLeg && hip ? "observed" : "standing";
    const wantedPosition=hip && tracking ? [hip[0]*ratio,activeLeg ? floor+(hip[1]-floor-clearance)*ratio+soleOffset : floor+standingHeight,hip[2]*ratio]
      : [previousPosition?.[0] ?? restHip[0],floor+standingHeight,previousPosition?.[2] ?? restHip[2]];
    // Integrate a transition boundary exactly, independently of the frame rate.
    const response=(slow,remaining)=>{
      const slowTime=slow ? elapsed : Math.min(elapsed,remaining);
      return 1-Math.exp(-slowTime/.25-(elapsed-slowTime)/.06);
    };
    if (previousHeightSource && previousHeightSource!==heightSource) heightTransition=1;
    const positionAlpha=response(heightSource==="standing",heightTransition);
    heightTransition=Math.max(0,heightTransition-elapsed); previousHeightSource=heightSource;
    const rotations = {}, worlds = {}, visiting = new Set();
    function solve(name) {
      if (worlds[name]) return worlds[name];
      if (visiting.has(name)) return rootQ; // Malformed rest data cannot recurse forever.
      visiting.add(name);
      const p = parent(name), pq = p && names.includes(p) ? solve(p) : rootQ;
      const wanted = targets[name] ? multiply(inverse(pq),targets[name]) : localRest(name);
      if (previousSources[name] && sources[name]!==previousSources[name] && (slowSource(sources[name]) || slowSource(previousSources[name]))) transitions[name]=1;
      const alpha=response(slowSource(sources[name]),transitions[name] || 0);
      rotations[name] = previous ? slerp(previous[name] || localRest(name),wanted,alpha) : wanted;
      worlds[name] = multiply(pq,wanted); visiting.delete(name); return worlds[name];
    }
    names.forEach(solve);
    for (const n of names) transitions[n]=Math.max(0,(transitions[n] || 0)-elapsed);
    const hipsPosition = previousPosition ? add(scale(previousPosition,1-positionAlpha),scale(wantedPosition,positionAlpha)) : wantedPosition;
    previous = rotations; previousPosition = hipsPosition; previousSources=sources;
    return { rotations, hipsPosition, scale:ratio, sources, tracking };
  };
}
