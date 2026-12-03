/** Synthetic poses for UI tests only; these are not accuracy measurements. */
export function previewFixture({ world = "board_floor", demo = true, partial = false } = {}) {
  const points = [
    [0, 1.72, -.08], [-.035, 1.76, -.07], [.035, 1.76, -.07], [-.09, 1.72, 0], [.09, 1.72, 0],
    [-.22, 1.48, 0], [.22, 1.48, 0], [-.38, 1.23, -.03], [.38, 1.23, -.03], [-.48, 1, -.12], [.48, 1, -.12],
    [-.15, .95, 0], [.15, .95, 0], [-.15, .53, -.02], [.15, .53, -.02], [-.15, .12, 0], [.15, .12, 0],
    [-.12, .04, -.18], [-.2, .04, -.16], [-.15, .04, .07], [.12, .04, -.18], [.2, .04, -.16], [.15, .04, .07],
    [-.15, .04, -.2], [.15, .04, -.2],
  ];
  const calibrated = world !== "none";
  return { world, demo, age_ms: 18, floor_y: 0,
    joints: points.map((position, i) => ({ position: calibrated && !(partial && (i === 7 || i >= 13)) ? position : null, quality: partial && (i === 7 || i >= 13) ? "Lost" : i < 15 ? "High" : i < 20 ? "Medium" : "Low", mode: i === 9 ? "Monocular" : i === 10 ? "Predicted" : "MultiView", views: 2 })),
    trackers: calibrated ? [["Hip", [0, .95, 0]], ["LeftFoot", [-.15, .04, -.07]], ["RightFoot", [.15, .04, -.07]]].filter(([role]) => !partial || role === "Hip").map(([role, position]) => ({ role, position, rotation: [0, 0, 0, 1], quality: "Good", rotation_quality: "Good" })) : [],
    cameras: [0, 1].map(i => ({ key: `0:${i}`, label: `カメラ ${i + 1}`, state: "Active", weight: 1,
      position: calibrated ? i ? [2, 1.4, 0] : [0, 1.4, -2.5] : null,
      rotation: i ? [-Math.SQRT1_2, 0, Math.SQRT1_2, 0] : [0, 0, 1, 0], fov_deg: [65, 45], size: [640, 480] })),
    vr: { head: world === "vr" ? { position: [0, 1.78, -.05], rotation: [0, 0, 0, 1], age_ms: 5 } : null,
      left_wrist: world === "vr" ? { position: [-.49, 1.01, -.1], rotation: [0, 0, 0, 1], age_ms: 5 } : null, right_wrist: null },
    views: [0, 1].map(i => ({ key: `0:${i}`, label: `カメラ ${i + 1}`, size: i ? [480, 640] : [640, 480], age_ms: 21,
      keypoints: points.map((p, j) => [i ? 240 + p[0] * 160 : 320 - p[0] * 180, i ? 600 - p[1] * 310 : 450 - p[1] * 230, j < 15 ? .95 : j < 20 ? .65 : .35]) })),
    truth: demo && calibrated ? { joints: points.map(p => [p[0] + .025, p[1], p[2] + .025]) } : null,
  };
}

/** Display-only plane for preview/VRM tests before calibration. */
export function provisionalFixture() {
  const data=previewFixture({world:"body_floor",partial:true});
  data.world="provisional"; data.trackers=[]; data.truth=null;
  data.joints.forEach(j=>{ if(j.position) {j.position[2]=0;j.quality="Degraded";j.mode="Provisional";j.views=1;} });
  data.provisional={joints:data.joints.filter(j=>j.position).length,reason:"uncalibrated",camera:"カメラ 1"};
  data.cameras=[{...data.cameras[0],state:"Provisional",weight:0}]; data.views=data.views.slice(0,1);
  return data;
}
