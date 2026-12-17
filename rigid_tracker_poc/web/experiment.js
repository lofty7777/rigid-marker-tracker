const $ = (id) => document.getElementById(id);
const AXES = ["x", "y", "z"];
let backend = null;
let activeExperiment = "static";
let running = false;
let cancelRequested = false;
let recordingActive = false;
let lastRecordingPath = null;
let plan = [];
let currentTrialIndex = -1;
let results = [];
let reports = [];
let baselinePose = null;
let expPhoneFinder = null;

class CancelledError extends Error {}

function log(message) {
  const time = new Date().toLocaleTimeString();
  $("exp-log").textContent += `[${time}] ${message}\n`;
  $("exp-log").scrollTop = $("exp-log").scrollHeight;
}

async function api(path, body = null) {
  const options = body === null ? {cache: "no-store"} : {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body)};
  const response = await fetch(path, options);
  let payload;
  try { payload = await response.json(); } catch (_) { throw new Error(`HTTP ${response.status}`); }
  if (!response.ok || (body !== null && !payload.ok)) throw new Error(payload.error || `HTTP ${response.status}`);
  return body === null ? payload : payload.data;
}

function status() { return api("/api/status"); }

function prompt(title, detail, tone = "neutral") {
  $("prompt-title").textContent = title;
  $("prompt-detail").textContent = detail;
  $("prompt-box").className = `prompt-box ${tone}`;
}

function sleep(ms) { return new Promise((resolve) => setTimeout(resolve, ms)); }

function parseNumbers(text, label) {
  const values = text.replaceAll("，", ",").split(/[,;\s]+/).filter(Boolean).map(Number);
  if (!values.length || values.some((value) => !Number.isFinite(value) || value <= 0)) throw new Error(`${label}必须是正数列表`);
  return values;
}

function positiveNumber(id, label) {
  const value = Number($(id).value);
  if (!Number.isFinite(value) || value <= 0) throw new Error(`${label}必须为正数`);
  return value;
}

function fmt(value, digits = 3, signed = false) {
  if (value === null || value === undefined || !Number.isFinite(Number(value))) return "—";
  const number = Number(value);
  return `${signed && number >= 0 ? "+" : ""}${number.toFixed(digits)}`;
}

function escapeHtml(value) {
  return String(value).replace(/[&<>"']/g, (char) => ({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[char]));
}

function setProgress(fraction, text, trialIndex = currentTrialIndex) {
  $("exp-progress").style.width = `${Math.max(0, Math.min(100, fraction * 100))}%`;
  $("exp-progress-text").textContent = text || (plan.length ? `试验 ${Math.max(1, trialIndex + 1)}/${plan.length}` : "未开始");
}

function checkCancelled() { if (cancelRequested) throw new CancelledError("用户终止"); }

async function hold(milliseconds, title, detail, tone = "warn", partialBase = 0, partialSpan = 1) {
  const end = performance.now() + milliseconds;
  while (true) {
    checkCancelled();
    const remaining = Math.max(0, end - performance.now());
    prompt(title, `${detail}（${(remaining / 1000).toFixed(1)} 秒）`, tone);
    if (plan.length) {
      const fraction = (currentTrialIndex + partialBase + partialSpan * (1 - remaining / milliseconds)) / plan.length;
      setProgress(fraction);
    }
    if (remaining <= 0) break;
    await sleep(Math.min(100, remaining));
  }
}

function renderSourceFields() {
  const url = $("exp-source-type").value === "url";
  $("exp-url-wrap").classList.toggle("hidden", !url);
  $("exp-device-wrap").classList.toggle("hidden", url);
}

function showStream(show) {
  if (show) {
    if (!$("exp-stream").getAttribute("src")) $("exp-stream").src = `/video.mjpg?t=${Date.now()}`;
    $("exp-stream").style.display = "block";
    $("exp-no-video").style.display = "none";
  } else {
    $("exp-stream").removeAttribute("src");
    $("exp-stream").style.display = "none";
    $("exp-no-video").style.display = "block";
  }
}

function renderBackend() {
  if (!backend) return;
  const camera = backend.camera;
  $("exp-camera-info").textContent = camera.started
    ? `${camera.reconnecting ? "自动重连中，正在等待手机恢复 · 上次画面 · " : ""}当前输入：${camera.source} · ${camera.width}×${camera.height} · 处理 ${fmt(camera.processed_fps, 1)} FPS / ${fmt(camera.processing_ms, 1)} ms每帧 · 模式 ${camera.mode}`
    : "尚未打开摄像头";
  $("exp-camera-info").style.color = camera.reconnecting ? "#9a5600" : "";
  $("exp-server-state").textContent = camera.error ? "摄像头错误" : camera.reconnecting ? "自动重连中" : "本机服务正常";
  $("exp-server-state").className = `pill ${camera.error ? "bad" : camera.reconnecting ? "warn" : "good"}`;
  if (!running && camera.started && !running) {
    // Do not override an experiment prompt while a trial is active.
    if ($("exp-progress-text").textContent === "未开始") {
      prompt("摄像头已连接", `模式：${camera.mode}；${camera.error || "可以开始实验"}`, camera.error ? "bad" : "good");
    }
  }
}

async function pollBackend() {
  try { backend = await status(); renderBackend(); }
  catch (_) { $("exp-server-state").textContent = "后台已断开"; $("exp-server-state").className = "pill bad"; }
}

async function openCamera() {
  try {
    const type = $("exp-source-type").value;
    const payload = {source_type: type, width: Number($("source-width")?.value || 1280), height: Number($("source-height")?.value || 720), fps: 30};
    if (type === "url") { payload.url = $("exp-url").value.trim(); localStorage.setItem("phoneStreamUrl", payload.url); }
    else payload.camera_index = Number($("exp-device").value);
    $("exp-open").disabled = true;
    backend = await api("/api/camera/start", payload);
    showStream(true);
    log(`已打开输入：${backend.camera.source} ${backend.camera.width}×${backend.camera.height}`);
    prompt("摄像头已打开", "请先确认手机画面清晰、目标板完整可见。", "good");
  } catch (error) { prompt("打开失败", error.message, "bad"); log(`打开失败：${error.message}`); }
  finally { $("exp-open").disabled = false; }
}

async function closeCamera() {
  if (running) return;
  try { backend = await api("/api/camera/stop"); showStream(false); prompt("摄像头已关闭", "重新打开后才能开始实验。"); log("摄像头已关闭"); }
  catch (error) { log(`关闭失败：${error.message}`); }
}

function selectExperiment(type) {
  if (running) return;
  activeExperiment = type;
  document.querySelectorAll(".exp-tabs button").forEach((button) => button.classList.toggle("active", button.dataset.exp === type));
  document.querySelectorAll(".cfg-panel").forEach((panel) => panel.classList.add("hidden"));
  $(`cfg-${type}`).classList.remove("hidden");
  renderResults();
}

function buildPlan() {
  const trials = [];
  if (activeExperiment === "static") {
    trials.push({kind: "static", label: "static_60cm", distanceCm: positiveNumber("static-distance", "标称距离"), duration: positiveNumber("static-duration", "记录秒数"), settle: Number($("static-settle").value)});
  } else if (activeExperiment === "position") {
    const axis = $("pos-axis").value, direction = Number($("pos-direction").value);
    const levels = parseNumbers($("pos-levels").value, "实际距离");
    const repeats = Math.trunc(positiveNumber("pos-repeats", "重复次数"));
    const windowFrames = Math.trunc(positiveNumber("pos-window", "真值窗口帧数"));
    const before = positiveNumber("pos-before", "初态保持秒数"), after = positiveNumber("pos-after", "末态保持秒数");
    for (const distance of levels) for (let repeat = 1; repeat <= repeats; repeat++) {
      trials.push({kind: "position", label: `pos_${axis}_${direction > 0 ? "pos" : "neg"}_${String(distance).replace(".", "p")}mm_r${repeat}`, axis, direction, distance, repeat, windowFrames, before, after});
    }
  } else if (activeExperiment === "rotation") {
    const axis = $("rot-axis").value, direction = Number($("rot-direction").value), frame = $("rot-frame").value;
    const levels = parseNumbers($("rot-levels").value, "实际角度");
    const repeats = Math.trunc(positiveNumber("rot-repeats", "重复次数"));
    const windowFrames = Math.trunc(positiveNumber("rot-window", "真值窗口帧数"));
    const before = positiveNumber("rot-before", "初态保持秒数"), after = positiveNumber("rot-after", "末态保持秒数");
    for (const angle of levels) for (let repeat = 1; repeat <= repeats; repeat++) {
      trials.push({kind: "rotation", label: `rot_${axis}_${direction > 0 ? "pos" : "neg"}_${String(angle).replace(".", "p")}deg_r${repeat}`, axis, direction, angle, repeat, frame, windowFrames, before, after});
    }
  } else if (activeExperiment === "distance") {
    const levels = parseNumbers($("dist-levels").value, "距离");
    const duration = positiveNumber("dist-duration", "记录秒数"), repeats = Math.trunc(positiveNumber("dist-repeats", "重复次数")), settle = Number($("dist-settle").value);
    for (const distance of levels) for (let repeat = 1; repeat <= repeats; repeat++) trials.push({kind: "distance", label: `distance_${String(distance).replace(".", "p")}cm_r${repeat}`, distanceCm: distance, duration, settle, repeat});
  } else if (activeExperiment === "occlusion") {
    const duration = positiveNumber("occ-duration", "记录秒数"), settle = Number($("occ-settle").value);
    const cases = [
      {caseName: "full", label: "occ_full_4", expectedVisible: 4, prompt: "全部 4 个标记可见", keep: "保持 ID 10、11、12、13 全部露出。"},
      {caseName: "one_missing", label: "occ_missing_12", expectedVisible: 3, prompt: "遮住 ID 12，保持 3 个可见", keep: "保持完全遮住 ID 12，ID 10、11、13 露出。"},
      {caseName: "adjacent_two", label: "occ_visible_10_11", expectedVisible: 2, prompt: "留相邻标记 10、11", keep: "遮住 ID 12、13，只留相邻的 ID 10、11。"},
      {caseName: "diagonal_two", label: "occ_visible_10_13", expectedVisible: 2, prompt: "留对角标记 10、13", keep: "遮住 ID 11、12，只留对角的 ID 10、13。"},
      {caseName: "none", label: "occ_all_hidden", expectedVisible: 0, prompt: "遮住全部 4 个标记", keep: "完全盖住所有标记，保持板固定。"},
    ];
    for (const item of cases) trials.push({kind: "occlusion", ...item, duration, settle});
    if ($("occ-include-recovery").checked) trials.push({kind: "occlusion", caseName: "recovery", label: "occ_loss_recovery", expectedVisible: 4, duration, settle, recovery: true});
  } else if (activeExperiment === "motion") {
    trials.push({kind: "motion", label: "motion_filter_lag", leg: positiveNumber("motion-leg", "每段秒数"), maxLagMs: positiveNumber("motion-maxlag", "最大滞后毫秒")});
  }
  if (!trials.length) throw new Error("没有可执行的试验");
  return trials;
}

async function waitTrackingValid(timeoutS = 20, expectedVisible = 4) {
  const end = performance.now() + timeoutS * 1000;
  while (performance.now() < end) {
    checkCancelled();
    const s = await status(); backend = s; renderBackend();
    if (s.camera.mode === "tracking" && s.tracking.valid && s.tracking.visible_ids.length >= expectedVisible) return s;
    prompt("等待稳定追踪", `请让目标板完整可见并保持清晰：${s.tracking.reason || "等待中"}`, "warn");
    await sleep(200);
  }
  throw new Error("等待目标追踪超时：请检查画面、标定和标记是否完整");
}

async function waitInvalidWithZeroVisible(timeoutS = 10) {
  const end = performance.now() + timeoutS * 1000;
  while (performance.now() < end) {
    checkCancelled();
    const s = await status(); backend = s;
    if (s.camera.mode === "tracking" && !s.tracking.valid && (s.tracking.visible_ids || []).length === 0) return s;
    prompt("等待全部遮挡", `当前仍可见 ${(s.tracking.visible_ids || []).join(", ") || "—"}；请盖住所有标记。`, "warn");
    await sleep(200);
  }
  throw new Error("超时：尚未检测到0个可见标记");
}

async function beginRecording(label) {
  const s = await api("/api/recording/start", {label});
  recordingActive = true;
  lastRecordingPath = s.recording.path;
  log(`开始记录 ${lastRecordingPath}`);
  return lastRecordingPath;
}

async function endRecording() {
  if (!recordingActive) return lastRecordingPath;
  const oldPath = lastRecordingPath;
  try { await api("/api/recording/stop", {}); }
  finally { recordingActive = false; }
  log(`停止记录 ${oldPath}`);
  return oldPath;
}

async function analyzeTrial(trial, csvPath, analysisOptions) {
  prompt("正在分析", `${trial.label}：生成统计、图表和 Markdown 报告……`, "neutral");
  const response = await api("/api/analyze", {csv_path: csvPath, label: trial.label, ...analysisOptions});
  reports.push({label: trial.label, ...response, result: undefined});
  renderReports();
  log(`分析完成 ${response.output_dir}`);
  return response.result;
}

async function prepareExperiment() {
  backend = await status();
  if (!backend.camera.started) throw new Error("请先打开摄像头画面");
  // The guided single-target experiments keep the original single-target CSV schema.
  await api("/api/targets", {targets: ["A"]});
  // Offline raw/filter comparison requires filtered=1 rows. Enabling smoothing
  // does not alter the recorded raw PnP columns.
  await api("/api/tracking/filter", {enabled: true});
  if ((await status()).camera.mode !== "tracking") await api("/api/mode", {mode: "tracking"});
  prompt("准备追踪", "等待棋盘标定后的目标板稳定锁定，请让4个标记完整可见。", "warn");
  await waitTrackingValid(20, 4);
  await hold(1200, "追踪已锁定", "即将开始自动记录；实验期间不要关闭手机App或触碰相机。", "good");
}

async function runStatic(trial) {
  await waitTrackingValid();
  await hold(trial.settle * 1000, "记录前稳定等待", "保持板、相机和手机稳定，倒计时结束后自动开始60秒记录。", "good");
  const path = await beginRecording(trial.label);
  await hold(trial.duration * 1000, `静止记录 ${trial.duration} 秒`, `板固定在约 ${trial.distanceCm} cm。不要碰相机和板。`, "good");
  await endRecording();
  const analysis = await analyzeTrial(trial, path, {experiment_type: "static", condition: `静止 ${trial.distanceCm}cm，自动等待稳定后记录${trial.duration}s`, loss_threshold_s: 0.5});
  return {trial, analysis};
}

async function runPosition(trial) {
  const signed = trial.distance * trial.direction;
  await waitTrackingValid();
  const path = await beginRecording(trial.label);
  try {
    await hold(trial.before * 1000, "保持初始位置", `${trial.label}：先保持目标板不动，这一段用于计算初态。`, "good");
    const directionText = trial.direction > 0 ? "正向（X右/Y下/Z远离）" : "反向（X左/Y上/Z靠近）";
    await hold(5000, `移动到 ${trial.axis.toUpperCase()} ${signed >= 0 ? "+" : ""}${signed} mm`, `${directionText}。现在平稳移动；到达后停住并保持不动。`, "warn");
    await hold(trial.after * 1000, "保持最终位置", "不要再移动或转动目标板，这一段用于计算末态。", "good");
  } finally { await endRecording(); }
  const analysis = await analyzeTrial(trial, path, {experiment_type: "position", condition: `沿${trial.axis.toUpperCase()}轴真实位移${signed}mm，第${trial.repeat}次`, actual_distance_mm: signed, position_axis: trial.axis, baseline_samples: trial.windowFrames, end_samples: trial.windowFrames});
  return {trial, analysis};
}

async function runRotation(trial) {
  const signed = trial.angle * trial.direction;
  await waitTrackingValid();
  const path = await beginRecording(trial.label);
  try {
    await hold(trial.before * 1000, "保持初始姿态", `${trial.label}：目标板正对起始方向并保持不动。`, "good");
    await hold(5000, `绕 ${trial.axis.toUpperCase()} 轴转到 ${signed >= 0 ? "+" : ""}${signed}°`, `缓慢旋转到目标角度，避免平移；到达后停止并保持。`, "warn");
    await hold(trial.after * 1000, "保持最终姿态", "保持最终角度不变，这一段用于计算末态。", "good");
  } finally { await endRecording(); }
  const analysis = await analyzeTrial(trial, path, {experiment_type: "rotation", condition: `绕${trial.axis.toUpperCase()}轴真实旋转${signed}°，${trial.frame}参考系，第${trial.repeat}次`, actual_rotation_deg: signed, rotation_axis: trial.axis, rotation_frame: trial.frame, baseline_samples: trial.windowFrames, end_samples: trial.windowFrames});
  return {trial, analysis};
}

async function runDistance(trial) {
  await hold(trial.settle * 1000, `把目标板放到 ${trial.distanceCm} cm`, `用尺量摄像头到板的距离，摆正并保持全部标记可见。倒计时结束自动录制。`, "warn");
  await waitTrackingValid(15, 4);
  const path = await beginRecording(trial.label);
  await hold(trial.duration * 1000, `距离 ${trial.distanceCm} cm：保持静止`, `连续记录 ${trial.duration} 秒，不要移动相机或板。`, "good");
  await endRecording();
  const analysis = await analyzeTrial(trial, path, {experiment_type: "static", condition: `距离扫描 ${trial.distanceCm}cm，静止${trial.duration}s，第${trial.repeat}次`});
  return {trial, analysis};
}

async function runOcclusion(trial) {
  if (trial.caseName === "recovery") {
    await hold(trial.settle * 1000, "恢复试验准备：先全部露出", "请先移开所有遮挡，让 ID 10、11、12、13 完整可见；板保持原位。", "warn");
    await waitTrackingValid(15, 4);
    const path = await beginRecording(trial.label);
    try {
      await hold(1800, "保持全部可见", "恢复试验的基准阶段。", "good");
      await hold(3500, "现在完全遮住所有标记", "用卡片挡住全部四个标记，保持约3秒，让追踪进入丢失状态。", "bad");
      await hold(3800, "现在移开遮挡，重新全部露出", "移开卡片后保持板原位不动，等待追踪恢复。", "good");
    } finally { await endRecording(); }
    const analysis = await analyzeTrial(trial, path, {experiment_type: "tracking", condition: "全遮挡约3.5秒后重新露出，板固定", loss_threshold_s: 0.5});
    return {trial, analysis};
  }
  await hold(trial.settle * 1000, `遮挡布置：${trial.prompt}`, `${trial.keep} 保持手机和板的位置不变。`, "warn");
  if (trial.expectedVisible === 0) await waitInvalidWithZeroVisible(10);
  else {
    await waitTrackingValid(15, trial.expectedVisible);
    const s = await status();
    if (s.tracking.visible_ids.length !== trial.expectedVisible) throw new Error(`期望可见${trial.expectedVisible}个标记，实际是${s.tracking.visible_ids.join(",")}`);
  }
  const path = await beginRecording(trial.label);
  await hold(trial.duration * 1000, `保持遮挡：${trial.prompt}`, trial.keep, trial.expectedVisible === 0 ? "bad" : "good");
  await endRecording();
  const analysis = await analyzeTrial(trial, path, {experiment_type: "tracking", condition: `遮挡实验 ${trial.prompt}，板固定，记录${trial.duration}s`});
  return {trial, analysis};
}

async function runMotion(trial) {
  await waitTrackingValid(15, 4);
  const path = await beginRecording(trial.label);
  try {
    await hold(1200, "保持起始姿态", "平滑已开启，原始PnP也在记录；准备开始快速动作。", "good");
    await hold(trial.leg * 1000, "快速左右往返", "手持目标板左右快速移动，突然换向；保持全部标记可见。", "warn");
    await hold(trial.leg * 1000, "快速上下往返", "上下快速移动并突然停止/反向。", "warn");
    await hold(trial.leg * 1000, "快速 Roll / Pitch 旋转", "左右倾斜和上下俯仰快速变化，尽量不移动板中心。", "warn");
    await hold(trial.leg * 1000, "快速 Yaw 旋转与反向", "绕板Z轴快速左右转，随后突然反向。", "warn");
    await hold(2500, "突然停止并保持", "停止运动，保持目标可见直到记录结束。", "good");
  } finally { await endRecording(); }
  const analysis = await analyzeTrial(trial, path, {experiment_type: "filter", condition: "快速运动/急停/反向，平滑开启，原始与滤波同时记录", max_lag_ms: trial.maxLagMs});
  return {trial, analysis};
}

async function runTrial(trial, index) {
  currentTrialIndex = index;
  setProgress(index / plan.length, `试验 ${index + 1}/${plan.length}：${trial.label}`);
  log(`开始试验 ${index + 1}/${plan.length} ${trial.label}`);
  if (trial.kind === "static") return runStatic(trial);
  if (trial.kind === "position") return runPosition(trial);
  if (trial.kind === "rotation") return runRotation(trial);
  if (trial.kind === "distance") return runDistance(trial);
  if (trial.kind === "occlusion") return runOcclusion(trial);
  if (trial.kind === "motion") return runMotion(trial);
  throw new Error(`未知试验类型 ${trial.kind}`);
}

function stabilityPosition(analysis, scope) {
  const p = analysis?.stability?.[scope]?.position;
  if (!p?.available) return null;
  return {std: AXES.map((axis) => p.axes[axis].std_mm), composite: p.composite_3d_deviation.rms_mm, mean: AXES.map((axis) => p.axes[axis].mean_mm), q: analysis.stability[scope].orientation.mean_quaternion_xyzw};
}

function quatAngle(a, b) {
  if (!a || !b) return null;
  const dot = Math.min(1, Math.abs(a.reduce((sum, value, index) => sum + value * b[index], 0)));
  return 2 * Math.acos(dot) * 180 / Math.PI;
}

function occlDelta(analysis) {
  const current = stabilityPosition(analysis, "raw");
  if (!current || !baselinePose) return {position: null, rotation: null};
  return {position: Math.hypot(...current.mean.map((value, index) => value - baselinePose.mean[index])), rotation: quatAngle(current.q, baselinePose.q)};
}

function resultColumns(type) {
  if (type === "static") return ["试验", "有效%", "无效帧", "原始位置σ X/Y/Z mm", "滤波位置σ X/Y/Z mm", "原始姿态RMS°", "滤波姿态RMS°", "原始合成RMS mm", "滤波合成RMS mm", "RMSE px"];
  if (type === "position") return ["轴/次数", "真值mm", "原始测得mm", "原始主轴误差mm", "滤波测得mm", "滤波主轴误差mm", "原始斜率/R²", "滤波斜率/R²", "原始RMSE mm", "滤波RMSE mm"];
  if (type === "rotation") return ["轴/次数", "真值°", "原始角误差°", "滤波角误差°", "原始有符号测得°", "滤波有符号测得°", "原始误差向量°/XYZ"];
  if (type === "distance") return ["距离cm", "有效%", "无效帧", "原始σ X/Y/Z mm", "滤波σ X/Y/Z mm", "原始旋转RMS°", "滤波旋转RMS°", "RMSE px", "原始平均Z mm"];
  if (type === "occlusion") return ["遮挡条件", "有效%", "无效帧", "RMSE px", "相对全可见Δ位置mm", "相对全可见Δ姿态°", "丢失段/已恢复", "最长间隔s", "恢复时间s"];
  return ["试验", "原始最大速度mm/s", "位置滞后 X/Y/Z ms", "相关 X/Y/Z", "旋转滞后 ms", "旋转相关", "说明"];
}

function buildRow(record) {
  const {trial, analysis} = record;
  const raw = stabilityPosition(analysis, "raw"), filtered = stabilityPosition(analysis, "filtered");
  const counts = analysis.tracking_stability.frame_counts;
  const rmse = analysis.tracking_stability.reprojection_px.raw_rmse.mean;
  if (trial.kind === "static" || trial.kind === "distance") {
    const rawRot = analysis.stability.raw.orientation.angular_rms_deg, filtRot = analysis.stability.filtered.orientation.angular_rms_deg;
    return [trial.kind === "distance" ? trial.distanceCm : trial.label, fmt(counts.valid_percent, 1), counts.invalid_frames, raw ? raw.std.map((v) => fmt(v, 3)).join(" / ") : "—", filtered ? filtered.std.map((v) => fmt(v, 3)).join(" / ") : "—", fmt(rawRot), fmt(filtRot), fmt(raw?.composite), fmt(filtered?.composite), fmt(rmse)];
  }
  if (trial.kind === "position") {
    const truth = trial.distance * trial.direction, axis = "xyz".indexOf(trial.axis);
    const r = analysis.position_accuracy.raw, f = analysis.position_accuracy.filtered;
    return [`${trial.axis.toUpperCase()}/r${trial.repeat}`, truth, fmt(r.measured_displacement_xyz_mm[axis], 2, true), fmt(r.axis_error_mm[trial.axis], 2, true), f.available ? fmt(f.measured_displacement_xyz_mm[axis], 2, true) : "—", f.available ? fmt(f.axis_error_mm[trial.axis], 2, true) : "—", `${fmt(r.linear_fit.slope, 4)} / ${fmt(r.linear_fit.r_squared, 4)}`, f.available ? `${fmt(f.linear_fit.slope, 4)} / ${fmt(f.linear_fit.r_squared, 4)}` : "—", fmt(r.window_sample_error.rmse_mm), fmt(f.available ? f.window_sample_error.rmse_mm : null)];
  }
  if (trial.kind === "rotation") {
    const truth = trial.angle * trial.direction, r = analysis.rotation_accuracy.raw, f = analysis.rotation_accuracy.filtered;
    const vector = r.error_rotation_vector_deg;
    return [`${trial.axis.toUpperCase()}/r${trial.repeat}`, truth, fmt(r.angular_error_deg), fmt(f.available ? f.angular_error_deg : null), fmt(r.measured_signed_axis_angle_deg, 2, true), fmt(f.available ? f.measured_signed_axis_angle_deg : null, 2, true), `${fmt(vector.x, 2, true)}/${fmt(vector.y, 2, true)}/${fmt(vector.z, 2, true)}`];
  }
  if (trial.kind === "occlusion") {
    let delta = {position: null, rotation: null};
    if (trial.caseName === "full" && raw) baselinePose = raw;
    if (trial.caseName !== "full") delta = occlDelta(analysis);
    const loss = analysis.tracking_stability.loss_and_recovery;
    const recovered = loss.episodes.map((episode) => episode.recovery_time_from_first_invalid_s).filter((value) => value !== null);
    return [trial.prompt || "全遮挡后恢复", fmt(counts.valid_percent, 1), counts.invalid_frames, fmt(rmse), trial.caseName === "full" ? "0（基准）" : fmt(delta.position), trial.caseName === "full" ? "0（基准）" : fmt(delta.rotation), `${loss.invalid_episode_count}/${loss.recovered_episode_count}`, fmt(loss.longest_gap_s), recovered.length ? fmt(recovered[0]) : "—"];
  }
  const lag = analysis.filter_effect.phase_lag_during_motion;
  if (!lag.available) return [trial.label, "—", "—", "不适用", "—", "—", "—", lag.reason];
  const pos = AXES.map((axis) => lag.position_axes[axis]);
  const rawPeak = Math.max(...pos.map((item) => item.raw_peak_speed_mm_s));
  return [trial.label, fmt(rawPeak, 1), pos.map((p) => p.applicable ? fmt(p.lag_ms, 1, true) : "不适用").join(" / "), pos.map((p) => p.applicable ? fmt(p.normalized_correlation, 3) : "—").join(" / "), lag.rotation.applicable ? fmt(lag.rotation.lag_ms, 1, true) : "不适用", lag.rotation.applicable ? fmt(lag.rotation.normalized_correlation, 3) : "—", lag.rotation.applicable ? "正值为滤波更晚" : lag.rotation.reason];
}

function renderResults() {
  const visible = results.filter((record) => record.trial.kind === activeExperiment);
  const table = $("exp-results");
  const columns = resultColumns(activeExperiment);
  table.querySelector("thead").innerHTML = `<tr>${columns.map((name) => `<th>${escapeHtml(name)}</th>`).join("")}</tr>`;
  const body = table.querySelector("tbody");
  if (!visible.length) body.innerHTML = `<tr><td colspan="${columns.length}" class="hint">该实验尚无结果。</td></tr>`;
  else body.innerHTML = visible.map((record) => `<tr>${record.row.map((value) => `<td>${escapeHtml(value)}</td>`).join("")}</tr>`).join("");
  $("exp-result-count").textContent = `${results.length} 条`;
}

function renderReports() {
  const holder = $("exp-reports");
  holder.innerHTML = "";
  for (const item of reports.slice(-12).reverse()) {
    for (const [label, url] of [["报告", item.report_url], ["JSON", item.json_url], ["摘要CSV", item.summary_csv_url]]) {
      const link = document.createElement("a");
      link.href = url; link.target = "_blank"; link.textContent = `${item.label} · ${label}`;
      holder.appendChild(link);
    }
  }
}

function exportSummary() {
  const payload = {exported_at: new Date().toISOString(), experiment: activeExperiment, results: results.map((record) => ({trial: record.trial, metrics: record.row, analysis: record.analysis}))};
  const blob = new Blob([JSON.stringify(payload, null, 2)], {type: "application/json"});
  const link = document.createElement("a"); link.href = URL.createObjectURL(blob); link.download = `experiment_${activeExperiment}_${Date.now()}.json`; link.click(); URL.revokeObjectURL(link.href);
}

async function startExperiment() {
  if (running) return;
  running = true; cancelRequested = false; results = []; reports = []; baselinePose = null; currentTrialIndex = -1;
  $("exp-start").disabled = true; $("exp-cancel").disabled = false; $("exp-export").disabled = true;
  try {
    plan = buildPlan();
    currentTrialIndex = 0;
    log(`准备 ${plan.length} 条试验：${plan.map((trial) => trial.label).join(", ")}`);
    await prepareExperiment();
    for (let index = 0; index < plan.length; index++) {
      checkCancelled();
      const record = await runTrial(plan[index], index);
      record.row = buildRow(record);
      results.push(record);
      renderResults();
      log(`完成 ${plan[index].label}`);
    }
    currentTrialIndex = plan.length;
    setProgress(1, `完成 ${plan.length}/${plan.length}`);
    prompt("实验全部完成", "结果表、每条试验的 Markdown/JSON/CSV 报告均已保存。", "good");
  } catch (error) {
    if (error instanceof CancelledError) { prompt("实验已终止", "已保存此前完成的试验和当前已写入的记录。", "bad"); log("用户终止实验"); }
    else { prompt("实验失败", error.message, "bad"); log(`失败：${error.message}`); }
  } finally {
    try { await endRecording(); } catch (_) {}
    running = false; $("exp-start").disabled = false; $("exp-cancel").disabled = true; $("exp-export").disabled = results.length === 0;
  }
}

$("exp-source-type").addEventListener("change", () => { renderSourceFields(); expPhoneFinder?.render(); });
$("exp-url").addEventListener("input", () => expPhoneFinder?.render());
$("exp-open").addEventListener("click", openCamera);
$("exp-close").addEventListener("click", closeCamera);
document.querySelectorAll(".exp-tabs button").forEach((button) => button.addEventListener("click", () => selectExperiment(button.dataset.exp)));
$("exp-start").addEventListener("click", startExperiment);
$("exp-cancel").addEventListener("click", () => { cancelRequested = true; $("exp-cancel").disabled = true; prompt("正在终止", "等待当前步骤安全停止并保存日志……", "bad"); });
$("exp-export").addEventListener("click", exportSummary);
$("exp-clear-log").addEventListener("click", () => { $("exp-log").textContent = ""; });
$("pos-axis").addEventListener("change", () => { $("pos-levels").value = $("pos-axis").value === "y" ? "50,100,150" : $("pos-axis").value === "z" ? "50,100,200,300" : "50,100,150,200"; });

(async function initialize() {
  $("exp-url").value = localStorage.getItem("phoneStreamUrl") || "http://192.168.31.88:8080/video";
  expPhoneFinder = PhoneCameraFinder.create({
    container: $("phone-finder-exp"), mode: "single",
    getPreferredUrls: () => [$("exp-url").value],
    canSelect: () => !running && !backend?.camera?.started,
    onSelect: (camera) => {
      if (running || backend?.camera?.started) return;
      $("exp-source-type").value = "url"; renderSourceFields();
      $("exp-url").value = camera.url; localStorage.setItem("phoneStreamUrl", camera.url);
      prompt("已选择实验手机", `${camera.label} · ${camera.host}:${camera.port}。点击“打开/重开画面”后可开始实验。`, "good");
      log(`已选择实验手机：${camera.label} ${camera.host}:${camera.port}`);
    },
    onLog: log,
  });
  renderSourceFields(); renderResults();
  await pollBackend();
  if (backend?.camera?.started) showStream(true);
  setInterval(pollBackend, 300);
})();
