const $ = (id) => document.getElementById(id);
let state = null;
let busy = false;
let activeUrlsLoaded = false;
let stereoPhoneFinder = null;

function log(message) { const t = new Date().toLocaleTimeString(); $("stereo-log").textContent += `[${t}] ${message}\n`; $("stereo-log").scrollTop = $("stereo-log").scrollHeight; }
function fmt(v, d = 2, sign = false) { if (v === null || v === undefined || !Number.isFinite(Number(v))) return "—"; const n = Number(v); return `${sign && n >= 0 ? "+" : ""}${n.toFixed(d)}`; }
async function api(path, body = null) {
  const options = body === null ? {cache:"no-store"} : {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(body)};
  const response = await fetch(path, options); let payload; try { payload = await response.json(); } catch (_) { throw new Error(`HTTP ${response.status}`); }
  if (!response.ok || (body !== null && !payload.ok)) throw new Error(payload.error || `HTTP ${response.status}`);
  return body === null ? payload : payload.data;
}
async function action(name, operation) {
  if (busy) return; busy = true; render();
  try { const result = await operation(); if (result) state = result; log(`${name}完成`); }
  catch (error) { log(`${name}失败：${error.message}`); alert(`${name}失败：${error.message}`); }
  finally { busy = false; stereoPhoneFinder?.render(); render(); }
}
function stream(show) {
  for (const i of [1,2]) {
    const img = $(`stereo-stream${i}`), empty = $(`stereo-empty${i}`);
    if (show) { if (!img.getAttribute("src")) img.src = `/stereo/video/${i}.mjpg?t=${Date.now()}`; img.style.display = "block"; empty.style.display = "none"; }
    else { img.removeAttribute("src"); img.style.display = "none"; empty.style.display = "block"; }
  }
}
function poseCells(pose, world = false) {
  if (!pose?.valid) return [pose?.reason || "等待", "—", "—"];
  const p = pose.raw_position_m || []; const q = pose.raw_quaternion_xyzw || [];
  return ["有效", p.map(v => fmt(v * 1000, 2, true)).join(" / "), q.map(v => fmt(v, 4, true)).join("  ")];
}
function render() {
  if (!state) return;
  $("stereo-server").textContent = state.error ? "有错误" : "本机服务正常"; $("stereo-server").className = `pill ${state.error ? "bad" : "good"}`;
  const active = state.active;
  $("stereo-open-btn").disabled = busy; $("stereo-close-btn").disabled = busy || !active;
  $("stereo-camera-info").textContent = active ? `Camera1 ${state.cameras[1]?.width}×${state.cameras[1]?.height} · Camera2 ${state.cameras[2]?.width}×${state.cameras[2]?.height}${state.error ? " · " + state.error : ""}` : "尚未打开两路手机";
  document.querySelectorAll("[data-smode]").forEach(button => { button.disabled = busy || !active; button.classList.toggle("active", button.dataset.smode === state.mode); });
  for (const i of [1,2]) {
    const camera=state.cameras[i];
    $(`stereo-cam${i}-info`).textContent = active ? (camera?.reconnecting ? `自动重连中 · 上次 Frame ${camera.frame_id ?? "—"} · ${camera.url}` : `Frame ${camera?.frame_id ?? "等待"} · ${camera?.url}`) : "未连接";
    $(`stereo-cam${i}-info`).style.color = camera?.reconnecting ? "#b26000" : "";
  }
  const cal = state.calibration;
  $("stereo-saved-cal").textContent = cal.stereo_saved ? `stereo_calibration.json 已保存 · RMS ${fmt(cal.rms_px,3)} px · ${cal.frames} 对` : "尚无 stereo_calibration.json";
  const inCal = state.mode === "calibration";
  $("cal-a").textContent = `Camera1 ${inCal && cal.found1 ? "已找到棋盘" : "未找到棋盘"}`; $("cal-a").className = `pill ${inCal && cal.found1 ? "good" : "neutral"}`;
  $("cal-b").textContent = `Camera2 ${inCal && cal.found2 ? "已找到棋盘" : "未找到棋盘"}`; $("cal-b").className = `pill ${inCal && cal.found2 ? "good" : "neutral"}`;
  $("stereo-pair-count").textContent = `已采集 ${cal.captured} 对`;
  $("stereo-capture").disabled = busy || !inCal || !cal.found1 || !cal.found2; $("stereo-reset-cal").disabled = busy || !inCal || cal.captured === 0; $("stereo-run-cal").disabled = busy || !inCal || cal.captured < 10;
  for (const id of ["stereo-cols","stereo-rows","stereo-square"]) $(id).disabled = busy || inCal;
  const inTrack = state.mode === "tracking";
  $("stereo-mode-status").textContent = inTrack ? "世界坐标追踪" : state.mode === "calibration" ? "双摄标定" : active ? "双路预览" : "未启动";
  $("stereo-mode-status").className = `pill ${inTrack ? "good" : active ? "warn" : "neutral"}`;
  $("stereo-fps").textContent = inTrack ? `${fmt(state.processed_fps,1)} FPS` : active ? "双路预览" : "— FPS";
  $("stereo-skew").textContent = `主机到达帧时间差 ${fmt(state.skew_ms,1)} ms`;
  $("stereo-filter").checked = Boolean(state.filter_enabled); $("stereo-filter").disabled = busy || !inTrack;
  const rec = state.recording; $("stereo-record-start").disabled = busy || !inTrack || rec.active; $("stereo-record-stop").disabled = busy || !rec.active; $("stereo-record-info").textContent = rec.active ? `记录 ${rec.frames} 帧：${rec.path}` : "未记录";
  document.querySelectorAll('input[name="stargets"]').forEach(radio => { radio.checked = radio.value === state.active_targets.join("+"); radio.disabled = busy || rec.active; });
  const body = $("stereo-results").querySelector("tbody"); const rows = [];
  for (const key of state.active_targets) {
    const t = state.targets[key]; if (!t) continue; const a = poseCells(t.cam1), b = poseCells(t.cam2_world); rows.push(`<tr><td>${key === "A" ? "目标1 · 10–13" : "目标2 · 20–23"}</td><td>${a[0]} · ${(t.cam1?.visible_ids || []).join(",")}</td><td>${a[1]}</td><td>${a[2]}</td><td>${b[0]} · ${(t.cam2_world?.visible_ids || []).join(",")}</td><td>${b[1]}</td><td>${b[2]}</td><td>${fmt(t.delta_position_mm,2)}</td><td>${fmt(t.delta_rotation_deg,2)}</td></tr>`);
  }
  body.innerHTML = rows.join("") || '<tr><td colspan="9">先完成双摄标定并进入世界坐标追踪</td></tr>';
  if (state.error) $("stereo-camera-info").append(` · ERROR: ${state.error}`);
  renderSpatial(state);
}
async function poll() {
  try {
    state = await api("/api/stereo/status");
    if (state.active && !activeUrlsLoaded) {
      for (const i of [1,2]) {
        const url = state.cameras[i]?.url;
        if (url) { $(`stereo-url${i}`).value = url; localStorage.setItem(`stereoUrl${i}`, url); }
      }
      activeUrlsLoaded = true;
      stereoPhoneFinder?.render();
    }
    render(); stream(Boolean(state.active));
  } catch (_) { $("stereo-server").textContent = "后台断开"; $("stereo-server").className = "pill bad"; }
}

$("stereo-open-btn").addEventListener("click", () => action("打开双路画面", async () => { const r = await api("/api/stereo/start", {url1:$("stereo-url1").value.trim(), url2:$("stereo-url2").value.trim()}); localStorage.setItem("stereoUrl1", $("stereo-url1").value.trim()); localStorage.setItem("stereoUrl2", $("stereo-url2").value.trim()); stream(true); return r; }));
$("stereo-close-btn").addEventListener("click", () => action("关闭双路", async () => { const r = await api("/api/stereo/stop", {}); stream(false); return r; }));
document.querySelectorAll("[data-smode]").forEach(button => button.addEventListener("click", () => action("切换模式", async () => { const mode = button.dataset.smode; if (mode === "calibration") await api("/api/stereo/calibration/configure", {columns:Number($("stereo-cols").value),rows:Number($("stereo-rows").value),square_mm:Number($("stereo-square").value)}); return api("/api/stereo/mode", {mode}); })));
$("stereo-capture").addEventListener("click", () => action("采集棋盘对", async () => { const r = await api("/api/stereo/calibration/capture", {}); log(`已采集 ${r.calibration.captured} 对，主机时间差 ${fmt(state.skew_ms,1)} ms`); return r; }));
$("stereo-reset-cal").addEventListener("click", () => action("清空棋盘对", async () => api("/api/stereo/calibration/reset", {})));
$("stereo-run-cal").addEventListener("click", () => action("双摄联合标定", async () => { log("正在优化两个相机内参与相对外参，请稍候……"); const r = await api("/api/stereo/calibration/run", {}); log(`标定完成 RMS=${fmt(r.calibration.rms_px,4)} px`); return r; }));
$("stereo-filter").addEventListener("change", () => action("切换滤波", async () => api("/api/stereo/filter", {enabled:$("stereo-filter").checked})));
document.querySelectorAll('input[name="stargets"]').forEach(radio => radio.addEventListener("change", () => { if (radio.checked) action("切换目标", async () => api("/api/stereo/targets", {targets:radio.value.split("+")})); }));
$("stereo-record-start").addEventListener("click", () => action("开始双摄记录", async () => { const r = await api("/api/stereo/recording/start", {label:$("stereo-record-label").value}); log(`记录：${r.recording.path}`); return r; }));
$("stereo-record-stop").addEventListener("click", () => action("停止双摄记录", async () => { const old = state.recording.path; const r = await api("/api/stereo/recording/stop", {}); log(`已保存：${old}`); return r; }));
$("stereo-clear-log").addEventListener("click", () => { $("stereo-log").textContent = ""; });
$("spatial-stats-reset").addEventListener("click", () => action("清零静止统计", async () => api("/api/stereo/stability/reset", {})));
$("stereo-url1").value = localStorage.getItem("stereoUrl1") || "http://192.168.31.101:8080/video";
$("stereo-url2").value = localStorage.getItem("stereoUrl2") || "http://192.168.31.102:8080/video";
poll(); setInterval(poll, 350);

// ---- 3D scene: pure Canvas 2D projection, no external library or CDN ----
const sceneCanvas = $("stereo-scene");
const sceneCtx = sceneCanvas.getContext("2d");
const sceneView = {yaw:0.52, pitch:0.30, zoom:1, dragging:false, x:0, y:0};
const METHOD_COLORS = {cam1:"#4db8ff", cam2:"#ffad42", fused:"#5de28a"};
const vAdd = (a,b) => [a[0]+b[0],a[1]+b[1],a[2]+b[2]];
const vSub = (a,b) => [a[0]-b[0],a[1]-b[1],a[2]-b[2]];
const vScale = (a,s) => [a[0]*s,a[1]*s,a[2]*s];
const vDot = (a,b) => a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const vCross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const vLength = a => Math.hypot(a[0],a[1],a[2]);
const vUnit = a => { const d=vLength(a)||1; return [a[0]/d,a[1]/d,a[2]/d]; };
function matrixVector(R,p) { return [vDot(R[0],p),vDot(R[1],p),vDot(R[2],p)]; }
function quaternionMatrix(q) {
  const n=Math.hypot(q[0],q[1],q[2],q[3])||1, x=q[0]/n,y=q[1]/n,z=q[2]/n,w=q[3]/n;
  return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]];
}
// OpenCV world +Y points down in the image. Negate it only for screen-up.
function scenePoint(p) { return [p[0],-p[1],p[2]]; }
function cameraWorldPoint(camera,local) {
  return vAdd(matrixVector(camera.rotation_world_from_camera,local),camera.position_m);
}
function poseWorldPoint(pose,local) {
  const R=quaternionMatrix(pose.raw_quaternion_xyzw);
  return vAdd(matrixVector(R,local),pose.raw_position_m);
}
function projectPolyline(ctx,projection,points,color,width=1.5,alpha=1,dash=[]) {
  ctx.save(); ctx.globalAlpha=alpha; ctx.strokeStyle=color; ctx.lineWidth=width; ctx.setLineDash(dash); ctx.beginPath();
  let started=false;
  for (const point of points) { const q=projection(point); if (!q) { started=false; continue; } if (!started) { ctx.moveTo(q[0],q[1]); started=true; } else ctx.lineTo(q[0],q[1]); }
  ctx.stroke(); ctx.restore();
}
function projectedBounds(state,scene) {
  const points=[];
  for (const index of ["1","2"]) { const c=scene?.cameras?.[index]; if (c) points.push(scenePoint(c.position_m)); }
  for (const key of state.active_targets || []) {
    const target=scene?.targets?.[key]; if (!target) continue;
    for (const source of [state.targets?.[key]?.cam1,state.targets?.[key]?.cam2_world,state.targets?.[key]?.fused]) {
      if (!source?.valid || !source.raw_position_m) continue;
      for (const corner of target.board_corners_m) points.push(scenePoint(poseWorldPoint(source,corner)));
    }
  }
  if (!points.length) return {points:[[0,0,0],[0,0,0.65]],center:[0,0,0.325],span:0.40};
  const lo=[0,0,0],hi=[0,0,0];
  for (let axis=0;axis<3;axis++) { const values=points.map(p=>p[axis]); lo[axis]=Math.min(...values); hi[axis]=Math.max(...values); }
  const center=vScale(vAdd(lo,hi),0.5);
  const span=Math.max(0.20,...points.map(p=>vLength(vSub(p,center))));
  return {points,center,span};
}
function drawScene(current) {
  if (!current) return;
  const rect=sceneCanvas.getBoundingClientRect(); const width=Math.max(320,Math.round(rect.width)); const height=Math.max(300,Math.round(rect.height));
  const ratio=Math.min(window.devicePixelRatio||1,2); const pixelWidth=Math.round(width*ratio), pixelHeight=Math.round(height*ratio);
  if (sceneCanvas.width!==pixelWidth || sceneCanvas.height!==pixelHeight) { sceneCanvas.width=pixelWidth; sceneCanvas.height=pixelHeight; }
  sceneCtx.setTransform(ratio,0,0,ratio,0,0); sceneCtx.clearRect(0,0,width,height);
  const bg=sceneCtx.createLinearGradient(0,0,0,height); bg.addColorStop(0,"#0c1926"); bg.addColorStop(1,"#07111a"); sceneCtx.fillStyle=bg; sceneCtx.fillRect(0,0,width,height);
  const bounds=projectedBounds(current,current.scene); const center=bounds.center; const distance=bounds.span*2.75/sceneView.zoom;
  const cp=Math.cos(sceneView.pitch); const offset=[Math.sin(sceneView.yaw)*cp*distance,Math.sin(sceneView.pitch)*distance,-Math.cos(sceneView.yaw)*cp*distance];
  const eye=vAdd(center,offset); const forward=vUnit(vSub(center,eye)); const right=vUnit(vCross([0,1,0],forward)); const up=vCross(forward,right);
  const focal=Math.min(width,height)*1.14;
  const projection=p=>{ const rel=vSub(p,eye), depth=vDot(rel,forward); if (depth<=0.015) return null; return [width/2+vDot(rel,right)*focal/depth,height/2-vDot(rel,up)*focal/depth,depth]; };

  // Reference grid in a horizontal display plane below the optical axes.
  const floorY=-0.20, x0=center[0]-0.65, x1=center[0]+0.65, z0=Math.max(-0.25,center[2]-0.85), z1=center[2]+0.95;
  for (let i=0;i<=13;i++) { const x=x0+(x1-x0)*i/13; projectPolyline(sceneCtx,projection,[[x,floorY,z0],[x,floorY,z1]],"#34536b",1,0.45); }
  for (let i=0;i<=12;i++) { const z=z0+(z1-z0)*i/12; projectPolyline(sceneCtx,projection,[[x0,floorY,z],[x1,floorY,z]],"#34536b",1,0.45); }

  // Camera centers and viewing frusta transformed by the calibrated extrinsics.
  const hw=0.046,hh=0.035,dep=0.10;
  const cameraLines=[
    [[0,0,0],[-hw,-hh,dep]],[[0,0,0],[hw,-hh,dep]],[[0,0,0],[hw,hh,dep]],[[0,0,0],[-hw,hh,dep]],
    [[-hw,-hh,dep],[hw,-hh,dep]],[[hw,-hh,dep],[hw,hh,dep]],[[hw,hh,dep],[-hw,hh,dep]],[[-hw,hh,dep],[-hw,-hh,dep]],
  ];
  for (const [index,color] of [["1",METHOD_COLORS.cam1],["2",METHOD_COLORS.cam2]]) {
    const camera=current.scene?.cameras?.[index]; if (!camera) continue;
    const localToScene=local=>scenePoint(cameraWorldPoint(camera,local));
    for (const edge of cameraLines) projectPolyline(sceneCtx,projection,[localToScene(edge[0]),localToScene(edge[1])],color,2,0.95);
    const origin=projection(localToScene([0,0,0]));
    if (origin) { sceneCtx.save(); sceneCtx.fillStyle=color; sceneCtx.beginPath(); sceneCtx.arc(origin[0],origin[1],4.5,0,Math.PI*2); sceneCtx.fill(); sceneCtx.font="bold 12px Segoe UI"; sceneCtx.fillText(`Camera ${index}`,origin[0]+8,origin[1]-7); sceneCtx.restore(); }
  }
  // A small world optical-axis marker at Camera 1.
  const axisOrigin=scenePoint(current.scene?.cameras?.["1"]?.position_m || [0,0,0]);
  for (const [axis,color] of [[[0.11,0,0],"#ff6666"],[[0,0.11,0],"#65e67a"],[[0,0,0.11],"#669cff"]]) projectPolyline(sceneCtx,projection,[axisOrigin,vAdd(axisOrigin,axis)],color,1.5,0.75);

  drawSceneTrails(current,projection);
  for (const key of current.active_targets || []) {
    const target=current.scene?.targets?.[key]; const data=current.targets?.[key]; if (!target || !data) continue;
    for (const [method,color,dash] of [["cam1",METHOD_COLORS.cam1,[6,4]],["cam2",METHOD_COLORS.cam2,[3,3]],["fused",METHOD_COLORS.fused,[]]]) {
      const pose=data[method]; if (!pose?.valid || !pose.raw_position_m) continue;
      drawBoard(sceneCtx,projection,target,pose,color,method==="fused",dash,key);
    }
  }
  if (!current.scene?.cameras?.["2"]) { sceneCtx.save(); sceneCtx.fillStyle="#ffcf86"; sceneCtx.font="14px Segoe UI"; sceneCtx.fillText("Camera 2 外参尚未载入：请完成双目标定",width/2-190,height/2); sceneCtx.restore(); }
}
function drawSceneTrails(current,projection) {
  const gain=Number($("spatial-gain").value)||1;
  for (const key of current.active_targets || []) {
    for (const method of ["cam1","cam2","fused"]) {
      const summary=current.stability?.[key]?.[method]; const trail=summary?.trajectory_m || []; if (trail.length<2) continue;
      const mean=summary.mean_position_m || [0,0,0]; const points=trail.map(p=>scenePoint(mean.map((m,i)=>m+(p[i]-m)*gain)));
      projectPolyline(sceneCtx,projection,points,METHOD_COLORS[method],method==="fused"?2.4:1.4,0.88);
      const last=projection(points[points.length-1]); if (last) { sceneCtx.save(); sceneCtx.fillStyle=METHOD_COLORS[method]; sceneCtx.beginPath(); sceneCtx.arc(last[0],last[1],method==="fused"?3.3:2.3,0,Math.PI*2); sceneCtx.fill(); sceneCtx.restore(); }
    }
  }
}
function drawBoard(ctx,projection,target,pose,color,fused,dash,key) {
  const outline=target.board_corners_m.map(corner=>scenePoint(poseWorldPoint(pose,corner)));
  const points=outline.map(projection).filter(Boolean); if (points.length!==4) return;
  ctx.save(); ctx.beginPath(); points.forEach((p,i)=>i?ctx.lineTo(p[0],p[1]):ctx.moveTo(p[0],p[1])); ctx.closePath();
  if (fused) { ctx.fillStyle="rgba(75,210,128,0.17)"; ctx.fill(); }
  ctx.strokeStyle=color; ctx.lineWidth=fused?2.5:1.5; ctx.globalAlpha=fused?1:0.82; ctx.setLineDash(dash); ctx.stroke(); ctx.setLineDash([]); ctx.restore();
  if (!fused) return;
  for (const marker of target.markers) {
    const corners=marker.corners_m.map(c=>scenePoint(poseWorldPoint(pose,c))); const projected=corners.map(projection); if (projected.some(p=>!p)) continue;
    ctx.save(); ctx.fillStyle="rgba(10,27,24,0.64)"; ctx.strokeStyle="#aef2c7"; ctx.lineWidth=1; ctx.beginPath(); projected.forEach((p,i)=>i?ctx.lineTo(p[0],p[1]):ctx.moveTo(p[0],p[1])); ctx.closePath(); ctx.fill(); ctx.stroke();
    const center=projected.reduce((sum,p)=>[sum[0]+p[0]/4,sum[1]+p[1]/4],[0,0]); ctx.fillStyle="#e2ffe9"; ctx.font="bold 11px Consolas"; ctx.textAlign="center"; ctx.fillText(String(marker.id),center[0],center[1]+4); ctx.restore();
  }
  const origin=scenePoint(pose.raw_position_m); const R=quaternionMatrix(pose.raw_quaternion_xyzw); const length=0.075;
  for (const [local,axisColor] of [[[length,0,0],"#ff5959"],[[0,length,0],"#56dd70"],[[0,0,length],"#5797ff"]]) projectPolyline(ctx,projection,[origin,scenePoint(vAdd(poseWorldPoint(pose,[0,0,0]),matrixVector(R,local)))],axisColor,2.5,1);
  const label=projection(origin); if (label) { ctx.save(); ctx.fillStyle=color; ctx.font="bold 12px Segoe UI"; ctx.fillText(`目标 ${key} · 联合世界坐标`,label[0]+10,label[1]+18); ctx.restore(); }
}
function renderSpatial(current) {
  if (!current) return;
  const tracking=current.mode==="tracking"; const key=(current.active_targets||[]).find(k=>current.targets?.[k]?.fused?.valid) || current.active_targets?.[0];
  const fused=key ? current.targets?.[key]?.fused : null;
  $("spatial-mode").textContent=tracking?"世界坐标追踪":current.mode==="calibration"?"等待标定完成":current.active?"双路预览":"未启动";
  $("spatial-mode").className=`pill ${tracking?"good":current.active?"warn":"neutral"}`;
  $("spatial-fused-status").textContent=fused?.valid?"两路联合有效":fused?.reason||"等待两路有效目标";
  $("spatial-fused-status").className=`pill ${fused?.valid?"good":tracking?"warn":"neutral"}`;
  if (fused?.valid) {
    $("spatial-fused-xyz").textContent=fused.raw_position_m.map(v=>fmt(v*1000,2,true)).join(" / ")+" mm";
    $("spatial-fused-quat").textContent=fused.raw_quaternion_xyzw.map(v=>fmt(v,4,true)).join("  ");
    $("spatial-fused-rmse").textContent=`${fmt(fused.reprojection_rmse_px,3)} px · C1 ${fmt(fused.cam1_rmse_px,3)} / C2 ${fmt(fused.cam2_rmse_px,3)}`;
  } else { $("spatial-fused-xyz").textContent="— mm"; $("spatial-fused-quat").textContent="—"; $("spatial-fused-rmse").textContent="—"; }
  const rows=[]; const improvements=[];
  for (const targetKey of current.active_targets || []) {
    const label=targetKey==="A"?"目标 1":"目标 2"; const bucket=current.stability?.[targetKey];
    for (const [method,name] of [["cam1","Camera 1"],["cam2","Camera 2 → 世界"],["fused","两路联合"]]) {
      const s=bucket?.[method]; const ready=(s?.samples||0)>=2;
      rows.push(`<tr class="source-${method}"><td>${label}</td><td><i class="source-dot ${method}"></i>${name}</td><td>${s?.samples||0}</td><td>${ready?fmt(s.position_std_mm[0],3):"—"}</td><td>${ready?fmt(s.position_std_mm[1],3):"—"}</td><td>${ready?fmt(s.position_std_mm[2],3):"—"}</td><td>${ready?fmt(s.jitter_3d_mm,3):"—"}</td><td>${ready?fmt(s.rotation_rms_deg,3):"—"}</td></tr>`);
    }
    const a=bucket?.cam1,b=bucket?.cam2,f=bucket?.fused;
    if ((f?.samples||0)>=2 && f.jitter_3d_mm>0) {
      const reduction=(other)=>other>0?(other-f.jitter_3d_mm)/other*100:null; const r1=reduction(a.jitter_3d_mm),r2=reduction(b.jitter_3d_mm);
      improvements.push(`${label} 合成位置抖动：相对 Camera 1 ${r1>=0?"降低":"增加"} ${fmt(Math.abs(r1),1)}%，相对 Camera 2 ${r2>=0?"降低":"增加"} ${fmt(Math.abs(r2),1)}%。`);
    }
  }
  $("spatial-stats").querySelector("tbody").innerHTML=rows.join("") || '<tr><td colspan="8">进入追踪并让两路同时看到标记板后开始采样</td></tr>';
  $("spatial-improvement").textContent=improvements.length?improvements.join(" "):"板子静止后清零统计，保持 10–30 秒再比较。负改善表示联合结果反而更抖，需检查标定、时差和姿态歧义。";
  $("spatial-stats-reset").disabled=busy || !tracking;
  drawScene(current);
}

sceneCanvas.addEventListener("pointerdown",event=>{sceneView.dragging=true;sceneView.x=event.clientX;sceneView.y=event.clientY;sceneCanvas.setPointerCapture(event.pointerId);});
sceneCanvas.addEventListener("pointermove",event=>{if(!sceneView.dragging)return;sceneView.yaw-=(event.clientX-sceneView.x)*0.008;sceneView.pitch=Math.max(-0.10,Math.min(1.18,sceneView.pitch+(event.clientY-sceneView.y)*0.006));sceneView.x=event.clientX;sceneView.y=event.clientY;drawScene(state);});
sceneCanvas.addEventListener("pointerup",event=>{sceneView.dragging=false;try{sceneCanvas.releasePointerCapture(event.pointerId);}catch(_){}});
sceneCanvas.addEventListener("pointercancel",()=>{sceneView.dragging=false;});
sceneCanvas.addEventListener("wheel",event=>{event.preventDefault();sceneView.zoom=Math.max(0.38,Math.min(4,sceneView.zoom*Math.exp(-event.deltaY*0.0012)));drawScene(state);},{passive:false});
sceneCanvas.addEventListener("dblclick",()=>{sceneView.yaw=0.52;sceneView.pitch=0.30;sceneView.zoom=1;drawScene(state);});
$("spatial-gain").addEventListener("change",()=>drawScene(state));
window.addEventListener("resize",()=>drawScene(state));

stereoPhoneFinder = PhoneCameraFinder.create({
  container: $("phone-finder-stereo"), mode: "dual",
  getPreferredUrls: () => [$("stereo-url1").value.trim(), $("stereo-url2").value.trim()],
  canSelect: () => !busy && !state?.active,
  onSelect: (camera, slot) => {
    if (busy || state?.active) return;
    const other = slot === 1 ? 2 : 1;
    if ((camera.aliases || []).includes($(`stereo-url${other}`).value.trim())) {
      $(`stereo-url${other}`).value = ""; localStorage.removeItem(`stereoUrl${other}`);
    }
    $(`stereo-url${slot}`).value = camera.url; localStorage.setItem(`stereoUrl${slot}`, camera.url);
    log(`已把 ${camera.label} (${camera.host}:${camera.port}) 设为 Camera ${slot}`);
  },
  onLog: log,
});
for (const id of ["stereo-url1", "stereo-url2"]) $(id).addEventListener("input", () => stereoPhoneFinder?.render());
