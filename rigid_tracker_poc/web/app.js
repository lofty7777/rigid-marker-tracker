const $ = (id) => document.getElementById(id);
let state = null;
let lastError = "";
let actionBusy = false;
let mainPhoneFinder = null;

function addLog(message) {
  const time = new Date().toLocaleTimeString();
  $("log").textContent += `[${time}] ${message}\n`;
  $("log").scrollTop = $("log").scrollHeight;
}

async function post(path, body = {}) {
  const response = await fetch(path, {
    method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body)
  });
  let payload;
  try { payload = await response.json(); } catch (_) { throw new Error(`HTTP ${response.status}`); }
  if (!response.ok || !payload.ok) throw new Error(payload.error || `HTTP ${response.status}`);
  return payload.data;
}

async function runAction(label, operation) {
  if (actionBusy) return;
  actionBusy = true;
  try {
    const result = await operation();
    if (result) state = result;
    render();
    return result;
  } catch (error) {
    $("error-line").textContent = error.message;
    addLog(`失败：${error.message}`);
  } finally {
    actionBusy = false;
  }
}

function fmt(value, digits = 2, sign = false) {
  if (value === null || value === undefined || !Number.isFinite(Number(value))) return "-";
  const number = Number(value);
  return `${sign && number >= 0 ? "+" : ""}${number.toFixed(digits)}`;
}

function setPill(element, text, kind) {
  element.textContent = text;
  element.className = `pill ${kind}`;
}

function renderSourceFields() {
  const isUrl = $("source-type").value === "url";
  $("url-field").classList.toggle("hidden", !isUrl);
  $("device-field").classList.toggle("hidden", isUrl);
  $("source-width").disabled = isUrl;
  $("source-height").disabled = isUrl;
  $("source-fps").disabled = isUrl;
}

function startStreamImage() {
  $("video-stream").src = `/video.mjpg?t=${Date.now()}`;
  $("video-stream").style.display = "block";
  $("video-placeholder").style.display = "none";
}

function stopStreamImage() {
  $("video-stream").removeAttribute("src");
  $("video-stream").style.display = "none";
  $("video-placeholder").style.display = "flex";
}

function fillTargetPose(prefix, target, active) {
  if (active && target?.position_mm) {
    ["x", "y", "z"].forEach((axis, index) => { $(`${prefix}pose-${axis}`).textContent = fmt(target.position_mm[index], 2, true); });
    $(`${prefix}pose-q`).textContent = target.quaternion_xyzw.map((value) => fmt(value, 4, true)).join("  ");
    $(`${prefix}pose-rpy`).textContent = target.rpy_deg.map((value) => fmt(value, 2, true)).join(" / ");
    $(`${prefix}pose-error`).textContent = `${fmt(target.rmse_px, 3)} px（最大 ${fmt(target.max_error_px, 3)}）`;
    $(`${prefix}pose-body`).textContent = `${target.used_ids.join(",")} · ${target.corner_count} 角点`;
  } else {
    [`${prefix}pose-x`, `${prefix}pose-y`, `${prefix}pose-z`, `${prefix}pose-q`, `${prefix}pose-rpy`, `${prefix}pose-error`, `${prefix}pose-body`].forEach((id) => { $(id).textContent = "-"; });
  }
}

function render() {
  if (!state) return;
  const camera = state.camera, calibration = state.calibration, tracking = state.tracking, recording = state.recording;
  const started = camera.started;
  $("server-state").textContent = actionBusy ? "处理中" : camera.reconnecting ? "自动重连中" : (camera.error ? "有错误" : "本机服务正常");
  $("server-state").className = `pill ${camera.error ? "bad" : camera.reconnecting ? "warn" : "good"}`;
  $("camera-info").textContent = started
    ? `${camera.reconnecting ? "自动重连中 · 上次画面 · " : ""}${camera.source} · ${camera.width}×${camera.height} · 处理 ${fmt(camera.processed_fps, 1)} FPS · ${fmt(camera.processing_ms, 1)} ms/帧`
    : "尚未打开";
  $("camera-info").style.color = camera.reconnecting ? "#9a5600" : "";
  $("btn-open").disabled = actionBusy;
  $("btn-close").disabled = actionBusy || !started;
  document.querySelectorAll("input,select").forEach((element) => {
    if (element.id === "filter-enabled" || element.id === "cal-cols" || element.id === "cal-rows" || element.id === "cal-square") return;
    if (element.id === "record-label") return;
    if (element.id === "source-url" || element.id === "camera-index") element.disabled = started;
  });
  $("source-type").disabled = started;
  $("btn-snapshot").disabled = actionBusy || !started;

  $("btn-close").textContent = "关闭摄像头";
  document.querySelectorAll(".mode").forEach((button) => {
    button.disabled = actionBusy || !started;
    button.classList.toggle("active", started && button.dataset.mode === camera.mode);
  });
  $("cal-saved").textContent = calibration.saved
    ? `已保存：${calibration.saved_path} · 标定 RMS ${fmt(calibration.saved_rms_px, 3)} px`
    : "尚无 camera_calibration.json；追踪会以 UNCALIBRATED 运行";

  const inCal = camera.mode === "calibration";
  if (inCal) setPill($("cal-found"), calibration.found ? "棋盘已识别" : "未找到棋盘", calibration.found ? "good" : "warn");
  else setPill($("cal-found"), "未在标定模式", "neutral");
  $("cal-count").textContent = `已采集 ${calibration.captured} 帧`;
  $("btn-cal-capture").disabled = actionBusy || !inCal || !calibration.found || calibration.captured >= 60;
  $("btn-cal-reset").disabled = actionBusy || !inCal || calibration.captured === 0;
  $("btn-cal-run").disabled = actionBusy || !inCal || calibration.captured < calibration.minimum;
  ["cal-cols", "cal-rows", "cal-square"].forEach((id) => { $(id).disabled = actionBusy || inCal; });

  const inTracking = camera.mode === "tracking";
  const activeTargets = state.active_targets || ["A"];
  const dual = activeTargets.includes("B");
  const targets = state.targets || {A: tracking};
  const targetA = targets.A || tracking, targetB = targets.B;
  document.querySelectorAll('input[name="targets"]').forEach((radio) => {
    radio.checked = radio.value === activeTargets.join("+");
    radio.disabled = actionBusy || recording.active;
  });
  if (dual) {
    const aState = targetA?.valid ? "A锁定" : "A等待";
    const bState = targetB?.valid ? "B锁定" : "B等待";
    setPill($("tracking-state"), inTracking ? `${aState} · ${bState}` : "未在追踪模式", inTracking && targetA?.valid && targetB?.valid ? "good" : "warn");
    $("visible-info").textContent = inTracking ? `A [${(targetA?.visible_ids || []).join(",")}]  B [${(targetB?.visible_ids || []).join(",")}]` : "-";
  } else {
    if (inTracking && tracking.valid) setPill($("tracking-state"), "正在追踪", "good");
    else if (inTracking) setPill($("tracking-state"), tracking.reason || "等待目标", "warn");
    else setPill($("tracking-state"), "未在追踪模式", "neutral");
    $("visible-info").textContent = inTracking ? `可见 [${(tracking.visible_ids || []).join(", ")}]` : "-";
  }
  fillTargetPose("", targetA, inTracking);
  $("target-b-block").classList.toggle("hidden", !dual);
  fillTargetPose("b-", targetB, inTracking && dual);
  $("filter-enabled").disabled = actionBusy || !started;
  $("filter-enabled").checked = Boolean(state.filter_enabled);
  $("btn-record-start").disabled = actionBusy || !inTracking || recording.active;
  $("btn-record-stop").disabled = actionBusy || !recording.active;
  $("record-label").disabled = actionBusy || recording.active;
  $("record-info").textContent = recording.active ? `正在记录 ${recording.frames} 帧：${recording.path}` : "当前未记录";
  if (camera.error) $("error-line").textContent = camera.error;
}

async function refreshStatus() {
  if (actionBusy) return;
  try {
    const response = await fetch("/api/status", {cache: "no-store"});
    state = await response.json();
    render();
    const error = state.camera.error || "";
    if (error && error !== lastError) addLog(`摄像头错误：${error}`);
    lastError = error;
  } catch (_) {
    setPill($("server-state"), "与后台断开", "bad");
  }
}

async function initialize() {
  $("source-url").value = localStorage.getItem("phoneStreamUrl") || "http://192.168.31.88:8080/video";
  mainPhoneFinder = PhoneCameraFinder.create({
    container: $("phone-finder-main"), mode: "single",
    getPreferredUrls: () => [$("source-url").value],
    canSelect: () => Boolean(state && !state.camera.started && !actionBusy) || !state,
    onSelect: (camera) => {
      if (state?.camera?.started) return;
      $("source-type").value = "url"; renderSourceFields();
      $("source-url").value = camera.url; localStorage.setItem("phoneStreamUrl", camera.url);
      $("error-line").textContent = "";
      addLog(`已选择 ${camera.label}：${camera.host}:${camera.port}，点击“打开画面”开始`);
    },
    onLog: addLog,
  });
  $("source-url").addEventListener("input", () => mainPhoneFinder?.render());
  $("source-type").addEventListener("change", () => { renderSourceFields(); mainPhoneFinder?.render(); });
  renderSourceFields();
  await refreshStatus();
  if (state && state.camera.started) startStreamImage();
  setInterval(refreshStatus, 220);
}

$("btn-open").addEventListener("click", () => runAction("打开画面", async () => {
  const type = $("source-type").value;
  const payload = {source_type: type};
  if (type === "url") {
    payload.url = $("source-url").value.trim();
    localStorage.setItem("phoneStreamUrl", payload.url);
  } else payload.camera_index = Number($("camera-index").value);
  payload.width = Number($("source-width").value);
  payload.height = Number($("source-height").value);
  payload.fps = Number($("source-fps").value);
  const result = await post("/api/camera/start", payload);
  $("error-line").textContent = "";
  startStreamImage();
  addLog(`已打开 ${result.camera.source}：${result.camera.width}×${result.camera.height}`);
  return result;
}));

$("btn-close").addEventListener("click", () => runAction("关闭摄像头", async () => {
  const result = await post("/api/camera/stop"); stopStreamImage(); addLog("摄像头已关闭"); return result;
}));

document.querySelectorAll('input[name="targets"]').forEach((radio) => radio.addEventListener("change", () => {
  if (!radio.checked) return;
  runAction("切换目标", async () => {
    const targets = radio.value.split("+");
    const result = await post("/api/targets", {targets});
    addLog(targets.length === 2 ? "切换到双目标：目标1 + 目标2" : "切换到单目标：目标1");
    return result;
  });
}));

document.querySelectorAll(".mode").forEach((button) => button.addEventListener("click", () => runAction("切换模式", async () => {
  const mode = button.dataset.mode;
  const result = await post("/api/mode", {mode});
  $("error-line").textContent = "";
  addLog(mode === "preview" ? "切换到实时预览" : mode === "calibration" ? "进入棋盘标定：请采集不同姿态" : "开始实时追踪");
  if (!actionBusy) startStreamImage();
  return result;
})));

$("btn-cal-capture").addEventListener("click", () => runAction("采集棋盘", async () => {
  const result = await post("/api/calibration/capture"); addLog(`采集棋盘样本：${result.calibration.captured} 帧`); return result;
}));
$("btn-cal-reset").addEventListener("click", () => runAction("清空样本", async () => {
  const result = await post("/api/calibration/reset"); addLog("已清空棋盘样本"); return result;
}));
$("btn-cal-run").addEventListener("click", () => runAction("计算内参", async () => {
  addLog("正在计算标定，请稍候……");
  const result = await post("/api/calibration/run");
  addLog(`标定已保存：${result.calibration.saved_path}，RMS ${fmt(result.calibration.saved_rms_px, 4)} px`);
  return result;
}));

$("filter-enabled").addEventListener("change", () => runAction("切换滤波", async () => {
  const enabled = $("filter-enabled").checked; const result = await post("/api/tracking/filter", {enabled}); addLog(enabled ? "已启用滤波" : "已切换为原始 PnP"); return result;
}));
$("btn-record-start").addEventListener("click", () => runAction("开始记录", async () => {
  const label = $("record-label").value.trim() || "test"; const result = await post("/api/recording/start", {label}); addLog(`开始记录：${result.recording.path}`); return result;
}));
$("btn-record-stop").addEventListener("click", () => runAction("停止记录", async () => {
  const oldPath = state.recording.path; const result = await post("/api/recording/stop"); addLog(`记录已保存：${oldPath || result.last_record_path || "logs"}`); return result;
}));
$("btn-snapshot").addEventListener("click", () => runAction("保存画面", async () => {
  const result = await post("/api/snapshot"); addLog(`画面已保存：${result.path}`); return null;
}));
$("btn-clear-log").addEventListener("click", () => { $("log").textContent = ""; });
$("video-stream").addEventListener("load", () => { $("video-placeholder").style.display = "none"; });
$("video-stream").addEventListener("error", () => { if (state && !state.camera.started) stopStreamImage(); });
initialize();
