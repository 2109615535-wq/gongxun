"use strict";
const names = {
  normal_material: "普通物资",
  core_material: "核心物资",
  casualty: "伤员",
  hazard: "危险目标",
  gripper: "夹爪",
  gripper_closed: "闭合夹爪",
  red_material_zone: "红方物资区",
  red_casualty_zone: "红方伤员区",
  blue_material_zone: "蓝方物资区",
  blue_casualty_zone: "蓝方伤员区",
};
const statuses = {
  DISABLED: "未开启",
  CONNECTING: "连接中",
  OK: "观测正常",
  STALE: "观测过期",
  CAMERA_FAULT: "相机异常",
  INFERENCE_FAULT: "推理异常",
  CALIBRATION_ERROR: "标定异常",
  RESOLUTION_MISMATCH: "分辨率不符",
  INVALID_DETECTIONS: "检测输入异常",
  REPLAY_ENDED: "回放结束",
  VIDEO_REPLAY: "当前为视频回放",
  STOPPED: "已停止",
  UNCONFIGURED: "待配置区域",
  NOT_APPLICABLE: "无核验任务",
  WAITING_TASK: "等待核验任务",
  WAITING_TASK_FRAME: "等待任务观测",
  CONFIRMING: "连续帧确认中",
  MATCH: "目标相符",
  MISMATCH: "物体不符",
  EMPTY: "区域为空",
  HAZARD: "危险目标",
  AMBIGUOUS: "多目标待判断",
  UNCLASSIFIED_OBJECT: "未分类物体待确认",
  MATCH_UNVERIFIED: "相符 · 待实车验证",
  MISMATCH_UNVERIFIED: "不符 · 待实车验证",
  EMPTY_UNVERIFIED: "空区 · 待实车验证",
  CONNECTED: "已连接",
  DISCONNECTED: "未接入",
  ERROR: "异常",
  LOADING: "加载中",
  NOT_LOADED: "未加载",
  READY: "已就绪",
};
const qualities = {
  local_checked: "局部独立检查通过",
  fit_only: "拟合完成 · 待独立检查",
  validated: "标定验证通过",
};
const invalidGripReasons = {
  empty_roi: "夹爪区无目标",
  occluded: "目标超出夹爪区或被遮挡",
  multiple_objects: "夹爪区有多个目标",
  hazard: "夹爪区有危险目标",
  unknown_object: "夹爪区有未识别物体",
  kind_mismatch: "目标类别与任务不符",
  locked_target_lost: "任务锁定目标丢失",
};
const byId = (id) => document.getElementById(id);
const label = (value) => statuses[value] || value || "—";
const mm = (value) =>
  Number.isFinite(value) ? `${value.toFixed(1)} mm` : "—";
let paused = false;
let lastState = null;
let failures = 0;
let taskFormDirty = false;
let taskSubmitting = false;
let datasetSubmitting = false;
let datasetError = "";
let serialRecordingSubmitting = false;
let serialRecordingRevision = 0;
let serialRecordingError = "";
let serialDownload = null;

function stopStream(role) {
  const image = byId(`${role}-image`);
  image.removeAttribute("src");
  image.hidden = true;
  byId(`${role}-empty`).hidden = false;
}

function getDisplayPosition(detection) {
  return [detection?.position_mm, detection?.display_position_mm].find(
    (point) => Number.isFinite(point?.x_right) && Number.isFinite(point?.y_forward),
  ) || null;
}

function setGripStatus(tone, detail) {
  const value = tone === "good" ? "夹取有效" : tone === "bad" ? "夹取无效" : "夹取待确认";
  const status = byId("grip-state");
  status.textContent = value;
  status.className = tone === "good" ? "positive" : tone === "bad" ? "warning" : "";
  byId("grip-detail").textContent = detail;
  const badge = byId("lower-grip-status");
  badge.textContent = value;
  badge.className = tone ? `badge ${tone}` : "badge";
  badge.title = detail;
}

function renderGrip(state) {
  const grip = state.gripper.visual;
  if (!state.gripper_config.roi_raw_xyxy)
    return setGripStatus("", "夹爪 ROI 待配置");
  if (!grip) return setGripStatus("", "等待下视观测");
  if (grip.result_valid && grip.match)
    return setGripStatus("good", `${names[grip.observed]} · 连续 ${grip.confirm_frames} 帧确认`);
  const reason = invalidGripReasons[grip.danger_reason];
  if (reason) return setGripStatus("bad", reason);
  if (grip.danger_reason === "roi_unverified")
    return setGripStatus("", "夹爪 ROI 待实车验证");
  if (grip.status === "CONFIRMING")
    return setGripStatus("", `${names[grip.observed] || "夹爪区核验"} · ${grip.count}/${grip.confirm_frames} 帧`);
  setGripStatus("", label(grip.status));
}

function renderCamera(role, camera) {
  const badge = byId(`${role}-status`);
  badge.textContent = label(camera.status);
  badge.className = `badge ${camera.status === "OK" ? "good" : camera.status === "DISABLED" ? "" : "bad"}`;
  const image = byId(`${role}-image`);
  if (!paused && camera.stream_available) {
    if (!image.getAttribute("src"))
      image.src = `/stream/${role}.mjpg?t=${Date.now()}`;
    image.hidden = false;
    byId(`${role}-empty`).hidden = true;
  } else {
    stopStream(role);
    byId(`${role}-empty`).querySelector("strong").textContent = paused
      ? "画面已暂停"
      : `等待${role === "upper" ? "上视" : "下视"}摄像头`;
  }
  byId(`${role}-mode`).textContent =
    camera.mode === "video" || camera.info?.kind === "video"
      ? "VIDEO REPLAY"
      : "LIVE INPUT";
  const fresh = camera.status === "OK" && Number.isFinite(camera.age_ms) &&
    camera.age_ms >= 0 && camera.age_ms < 300;
  const target = getDisplayPosition(camera.selected) ? camera.selected :
    camera.detections?.find((item) => item.name === "normal_material" && getDisplayPosition(item)) ||
    camera.detections?.find((item) => getDisplayPosition(item));
  const point = fresh ? getDisplayPosition(target) : null;
  byId(`${role}-x`).textContent = mm(point?.x_right);
  byId(`${role}-y`).textContent = mm(point?.y_forward);
  byId(`${role}-age`).textContent = Number.isFinite(camera.age_ms)
    ? `${Math.round(camera.age_ms)} ms`
    : "—";
  const quality = camera.calibration_quality || camera.info?.quality;
  const targetLabel = point ? ` · ${names[target.name] || target.name}${target.target_id ? ` #${target.target_id}` : ""}` : "";
  byId(`${role}-quality`).textContent = point ? `位置${targetLabel}` : qualities[quality] || "等待加载标定";
  byId(`${role}-inference`).textContent = Number.isFinite(camera.inference_ms)
    ? `检测 ${Number.isFinite(camera.processing_hz) ? camera.processing_hz.toFixed(1) : "—"} Hz · 画面 ${Number.isFinite(camera.info?.preview_hz) ? camera.info.preview_hz.toFixed(1) : "—"} Hz`
    : "推理 —";
  byId(`${role}-inference`).title = Number.isFinite(camera.inference_ms)
    ? `最近处理 ${Math.round(camera.inference_ms)} ms · 采集 ${Number.isFinite(camera.info?.capture_hz) ? camera.info.capture_hz.toFixed(1) : "—"} Hz`
    : "";
  const detections = byId(`${role}-detections`);
  detections.replaceChildren();
  for (const item of camera.detections || []) {
    const chip = document.createElement("span");
    chip.className = `detection ${item.name === "hazard" ? "hazard" : ""}`;
    const score = Number.isFinite(item.confidence) ? `${Math.round(item.confidence * 100)}%` : "布局纠正";
    chip.textContent = `${names[item.name] || item.name}${item.target_id ? ` #${item.target_id}` : ""} ${score}${item.inside_gripper_roi ? " · 夹爪区" : ""}`;
    if (item.confidence === null && Number.isFinite(item.model_confidence))
      chip.title = `原始检测 ${names[item.model_name] || item.model_name} ${Math.round(item.model_confidence * 100)}%`;
    const position = fresh ? getDisplayPosition(item) : null;
    if (position) {
      chip.textContent += ` · X ${mm(position.x_right)} · Y ${mm(position.y_forward)} · 距离 ${mm(position.ground_range)} · 方位 ${Number.isFinite(position.bearing_deg) ? `${position.bearing_deg.toFixed(2)}°` : "—"}`;
    }
    const entry = item.zone_entry;
    if (entry) {
      const zone = names[entry.zone_kind] || "安全区";
      chip.textContent += entry.result_valid
        ? ` · ${entry.object_inside ? `已进入${zone}` : `未完全进入${zone}`}`
        : entry.reason === "confirming" ? ` · 入仓确认 ${entry.confirm_count}/3` : " · 入仓待确认";
    }
    detections.append(chip);
  }
  if (!detections.childElementCount) detections.textContent = "暂无识别结果";
  byId(`${role}-error`).textContent = camera.error || "";
  byId(`${role}-error`).hidden = !camera.error;
}

function renderDataset(recording, connected = true) {
  const button = byId("dataset-recording");
  const feedback = byId("dataset-feedback");
  const active = Boolean(recording?.recording);
  button.textContent = active ? "停止录制" : "录制数据集";
  button.setAttribute("aria-pressed", String(active));
  button.disabled = !connected || datasetSubmitting || recording?.finalizing ||
    (!active && !recording?.available);

  let message = "等待上视摄像头";
  if (!connected) message = "服务连接中断";
  else if (datasetError) message = datasetError;
  else if (active) message = "正在录制上视原始画面";
  else if (recording?.finalizing) message = "正在保存录像";
  else if (recording?.error) message = recording.error;
  else if (recording?.pending.length) message = `等待电脑接收 ${recording.pending.length} 段录像`;
  else if (recording?.last_saved) {
    const saved = recording.last_saved;
    message = `已保存 ${saved.video}，抽取 ${saved.images} 张照片`;
  } else if (recording?.available) message = "上视原始画面";

  if (recording?.dropped_frames) message += ` · 丢帧 ${recording.dropped_frames}`;
  if (feedback.textContent !== message) feedback.textContent = message;
}

async function toggleDataset() {
  if (datasetSubmitting || !lastState?.dataset_recording) return;
  const recording = lastState.dataset_recording;
  datasetSubmitting = true;
  datasetError = "";
  renderDataset(recording);
  try {
    const response = await fetch("/api/dataset-recording", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ recording: !recording.recording }),
      signal: AbortSignal.timeout(3500),
    });
    if (!response.ok) throw new Error(await response.text());
    lastState.dataset_recording = await response.json();
  } catch (error) {
    datasetError = error.message || "录像操作失败";
  } finally {
    datasetSubmitting = false;
    renderDataset(lastState.dataset_recording, !failures);
  }
}

function renderSerialRecording(connected = true) {
  const recording = lastState?.serial_recording;
  const link = lastState?.link;
  const button = byId("serial-recording");
  const downloadButton = byId("serial-recording-download");
  const status = byId("serial-recording-status");
  const feedback = byId("serial-recording-feedback");
  const active = Boolean(recording?.recording);
  const download = serialDownload?.url === recording?.download_url ? serialDownload : null;
  const downloading = Boolean(serialDownload?.pending);

  button.textContent = active ? "结束并下载" : "开始记录串口报文";
  button.disabled = !connected || !recording || serialRecordingSubmitting || downloading;
  downloadButton.hidden = active || !recording?.download_url;
  downloadButton.disabled = !connected || serialRecordingSubmitting || downloading;
  downloadButton.textContent = download && !download.pending ? "重新下载" : "下载原始报文";

  const count = `已发送 ${recording?.frames ?? 0} 帧`;
  let message = "简易视觉串口未启用";
  if (!connected) message = recording ? `服务连接中断 · 上次${count}` : "服务连接中断";
  else if (active) message = `正在记录 · ${count}`;
  else if (recording?.download_url) message = `记录已结束 · ${count}`;
  else if (recording) message = "等待开始记录";
  if (status.textContent !== message) status.textContent = message;

  const details = [];
  const disconnected = connected && recording && link?.status !== "CONNECTED";
  if (disconnected) {
    details.push(active ? "串口连接中断，已记录内容保留" : `串口${label(link?.status)}`);
    if (link?.error) details.push(link.error);
  }
  if (recording?.short_writes) details.push(`串口短写 ${recording.short_writes} 次`);
  if (recording?.write_exceptions) details.push(`串口写入异常 ${recording.write_exceptions} 次`);
  if (recording?.error) details.push(recording.error);
  if (serialRecordingError) details.push(serialRecordingError);
  if (download?.message) details.push(download.message);
  message = details.join(" · ");
  feedback.hidden = !message;
  feedback.classList.toggle("warning", Boolean(
    disconnected || recording?.write_errors || recording?.error || serialRecordingError || download?.failed
  ));
  if (feedback.textContent !== message) feedback.textContent = message;
}

async function downloadSerialRecording(recording) {
  if (!recording?.download_url || serialDownload?.pending) return;
  const download = { url: recording.download_url, pending: true, message: "正在下载报文" };
  serialDownload = download;
  renderSerialRecording(!failures);
  try {
    const response = await fetch(download.url, { cache: "no-store" });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    const url = URL.createObjectURL(await response.blob());
    const link = document.createElement("a");
    link.href = url;
    link.download = recording.filename;
    document.body.append(link);
    link.click();
    link.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
    download.message = "已向浏览器发起下载";
  } catch (error) {
    download.failed = true;
    download.message = `下载失败 · ${error.message || "请重新下载"}`;
  } finally {
    download.pending = false;
    renderSerialRecording(!failures);
  }
}

async function toggleSerialRecording() {
  const recording = lastState?.serial_recording;
  if (!recording || serialRecordingSubmitting) return;
  serialRecordingSubmitting = true;
  serialRecordingError = "";
  renderSerialRecording(!failures);
  let completed;
  try {
    const response = await fetch("/api/serial-recording", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ recording: !recording.recording }),
      signal: AbortSignal.timeout(3500),
    });
    if (!response.ok) throw new Error(await response.text() || `HTTP ${response.status}`);
    const updated = await response.json();
    lastState.serial_recording = updated;
    if (recording.recording && updated.download_url) completed = updated;
  } catch (error) {
    serialRecordingError = `记录操作失败 · ${error.message || "请重试"}`;
  } finally {
    serialRecordingRevision += 1;
    serialRecordingSubmitting = false;
    renderSerialRecording(!failures);
  }
  if (completed) await downloadSerialRecording(completed);
}

function renderVisionConnection(cameras) {
  const connected = ["upper", "lower"].filter((role) => cameras?.[role]?.stream_available);
  const text = connected.length === 2 ? "双视已连接" : connected.length === 1
    ? (connected[0] === "upper" ? "上视已连接 · 下视暂无连接" : "下视已连接 · 上视暂无连接")
    : "暂无连接";
  const badge = byId("vision-connection");
  if (badge.textContent !== text) badge.textContent = text;
  badge.classList.toggle("good", connected.length === 2);
}

function render(state) {
  lastState = state;
  renderVisionConnection(state.cameras);
  renderDataset(state.dataset_recording);
  renderSerialRecording();
  for (const role of ["upper", "lower"])
    renderCamera(role, state.cameras[role]);
  const nav = state.navigation;
  byId("distance-source").textContent =
    nav.source === "upper"
      ? "上视主测距"
      : nav.source === "lower"
        ? "下视辅助测距"
        : "等待观测";
  byId("task-name").textContent = names[state.task.expected] || "等待任务";
  byId("task-source").textContent =
    state.task.source === "controller"
      ? `主控任务 ${state.task.task_id} · ${state.task.phase || state.task.state}`
      : state.task.expected
        ? `网页联调 · ${state.task.state || "IDLE"}`
        : `等待目标 · ${state.task.state || "IDLE"}`;
  renderGrip(state);
  byId("motion-state").textContent = nav.motion_valid
    ? "观测有效"
    : "控制条件未满足";
  byId("motion-state").className = nav.motion_valid ? "positive" : "warning";
  byId("hazard-state").textContent = nav.hazard_blocked
    ? "当前阶段禁止继续或观测待验证"
    : "测距与核验按验证状态输出";
  byId("hazard-state").className = nav.hazard_blocked ? "danger" : "";
  byId("controller-status").textContent = label(state.controller.status);
  byId("controller-state").textContent =
    state.controller.state ||
    (state.controller.status === "STALE" ? "主控状态已过期" : "等待主控状态");
  byId("controller-detail").textContent = state.controller.state
    ? `任务 ${state.controller.task_id} · 最近回传 ${Math.round(state.controller.age_ms)} ms`
    : "接入状态回传后，这里显示主控实际状态。";
  byId("debug-target").disabled =
    state.controller.status === "CONNECTED" ||
    Boolean(state.controller.session_id);
  byId("debug-state").disabled = byId("debug-target").disabled;
  byId("apply-task").disabled = byId("debug-target").disabled || taskSubmitting;
  if (
    state.task.source === "debug" &&
    !taskFormDirty &&
    document.activeElement !== byId("debug-target")
  ) {
    byId("debug-target").value = state.task.expected || "";
    byId("debug-state").value = state.task.state || "IDLE";
  }
  byId("runtime-tag").textContent =
    state.model.backend === "RKNN" ? "RK3588 NPU · 板端运行" : "电脑端视觉联调";
  byId("model-state").textContent = label(state.model.status);
  byId("model-state").title = state.model.error || "";
  byId("roi-state").textContent = !state.gripper_config.roi_raw_xyxy
    ? "待配置"
    : state.gripper_config.validated
      ? "已配置并验证"
      : "已配置 · 待实车验证";
  byId("serial-state").textContent = label(state.link.status);
  byId("serial-state").title = state.link.error || "";
  const results = state.task_results || [];
  const statusResult = results.find((r) => r.msg_type === "status");
  const verification = results.find((r) => r.msg_type === "verification");
  byId("task-ack").textContent = statusResult?.ack_seq == null ? "等待任务" : `#${statusResult.ack_seq}`;
  byId("verification-result").textContent = verification?.result_valid
    ? `${verification.roi_count} 个 · ${verification.danger_flag ? "禁止继续" : "核验通过"}`
    : "结果无效 · 禁止继续";
  byId("verification-result").title = verification?.danger_reason || "等待观测";
  byId("last-update").textContent =
    `最近更新 ${new Date().toLocaleTimeString("zh-CN")}`;
}

function disconnected() {
  renderVisionConnection();
  renderDataset(lastState?.dataset_recording, false);
  renderSerialRecording(false);
  byId("connection-alert").hidden = false;
  byId("service-status").textContent = "服务连接中断";
  byId("service-dot").className = "dot";
  for (const role of ["upper", "lower"]) {
    stopStream(role);
    renderCamera(role, {
      status: "STALE",
      detections: [],
      stream_available: false,
    });
  }
  byId("motion-state").textContent = "观测已失效";
  byId("motion-state").className = "warning";
  setGripStatus("", "等待下视新鲜观测");
  byId("distance-source").textContent = "等待观测";
  byId("task-name").textContent = "任务状态未知";
  byId("controller-state").textContent = "主控状态未知";
  byId("controller-status").textContent = "连接中断";
  byId("task-ack").textContent = "连接中断";
  byId("verification-result").textContent = "结果无效 · 禁止继续";
}

async function poll() {
  const recordingRevision = serialRecordingRevision;
  try {
    const response = await fetch("/api/status", {
      cache: "no-store",
      signal: AbortSignal.timeout(1500),
    });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    const state = await response.json();
    if (serialRecordingSubmitting || recordingRevision !== serialRecordingRevision)
      state.serial_recording = lastState?.serial_recording;
    render(state);
    failures = 0;
    byId("connection-alert").hidden = true;
    byId("service-status").textContent = "视觉服务在线";
    byId("service-dot").className = "dot on";
  } catch (_error) {
    failures += 1;
    disconnected();
  } finally {
    setTimeout(poll, failures ? 1000 : 250);
  }
}

byId("pause").addEventListener("click", () => {
  paused = !paused;
  byId("pause").textContent = paused ? "恢复画面" : "暂停画面";
  if (lastState && !failures) render(lastState);
});
byId("dataset-recording").addEventListener("click", toggleDataset);
byId("serial-recording").addEventListener("click", toggleSerialRecording);
byId("serial-recording-download").addEventListener("click", () => {
  downloadSerialRecording(lastState?.serial_recording);
});
async function applyTask() {
  if (taskSubmitting) return;
  taskFormDirty = true;
  taskSubmitting = true;
  byId("apply-task").disabled = true;
  try {
    const response = await fetch("/api/debug-task", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        expected: byId("debug-target").value || null,
        state: byId("debug-state").value.trim(),
      }),
      signal: AbortSignal.timeout(2000),
    });
    if (!response.ok) throw new Error(await response.text());
    taskFormDirty = false;
    byId("debug-feedback").textContent = "任务状态与目标已更新，等待连续帧观测";
  } catch (error) {
    byId("debug-feedback").textContent = `设置失败 · ${error.message}`;
  } finally {
    taskSubmitting = false;
    byId("apply-task").disabled = false;
  }
}
byId("debug-target").addEventListener("change", applyTask);
byId("apply-task").addEventListener("click", applyTask);
byId("debug-state").addEventListener("input", () => {
  taskFormDirty = true;
});
byId("debug-state").addEventListener("keydown", (event) => {
  if (event.key === "Enter") applyTask();
});

const roiCanvas = byId("roi-canvas");
const roiContext = roiCanvas.getContext("2d");
let roiImage = null;
let pendingRoi = null;
let roiStart = null;

function drawRoi() {
  roiContext.clearRect(0, 0, roiCanvas.width, roiCanvas.height);
  if (roiImage) roiContext.drawImage(roiImage, 0, 0);
  if (pendingRoi) {
    const [left, top, right, bottom] = pendingRoi;
    roiContext.strokeStyle = "#4cd6b0";
    roiContext.lineWidth = 2;
    roiContext.strokeRect(left, top, right - left, bottom - top);
    byId("roi-coordinates").textContent =
      `[${pendingRoi.join(", ")}] · 原图像素`;
  } else {
    byId("roi-coordinates").textContent = "拖动框选区域";
  }
  byId("save-roi").disabled =
    !pendingRoi ||
    pendingRoi[2] <= pendingRoi[0] ||
    pendingRoi[3] <= pendingRoi[1];
}

async function refreshRoi() {
  byId("save-roi").disabled = true;
  roiStart = null;
  try {
    const response = await fetch("/snapshot/lower-raw.jpg", {
      cache: "no-store",
      signal: AbortSignal.timeout(3000),
    });
    if (!response.ok) throw new Error("下视当前没有新鲜画面，请检查视频源");
    const nextImage = await createImageBitmap(await response.blob());
    if (roiImage) roiImage.close();
    roiImage = nextImage;
    roiCanvas.width = roiImage.width;
    roiCanvas.height = roiImage.height;
    pendingRoi = lastState?.gripper_config.roi_raw_xyxy?.slice() || null;
    drawRoi();
  } catch (error) {
    if (roiImage) roiImage.close();
    roiImage = null;
    pendingRoi = null;
    drawRoi();
    byId("roi-coordinates").textContent = error.message;
  }
}

function roiPoint(event) {
  const bounds = roiCanvas.getBoundingClientRect();
  return [
    Math.round(
      Math.max(
        0,
        Math.min(
          roiCanvas.width,
          ((event.clientX - bounds.left) * roiCanvas.width) / bounds.width,
        ),
      ),
    ),
    Math.round(
      Math.max(
        0,
        Math.min(
          roiCanvas.height,
          ((event.clientY - bounds.top) * roiCanvas.height) / bounds.height,
        ),
      ),
    ),
  ];
}

roiCanvas.addEventListener("pointerdown", (event) => {
  if (!roiImage) return;
  roiStart = roiPoint(event);
  roiCanvas.setPointerCapture(event.pointerId);
  pendingRoi = [...roiStart, ...roiStart];
  drawRoi();
});
roiCanvas.addEventListener("pointermove", (event) => {
  if (!roiStart) return;
  const point = roiPoint(event);
  pendingRoi = [
    Math.min(roiStart[0], point[0]),
    Math.min(roiStart[1], point[1]),
    Math.max(roiStart[0], point[0]),
    Math.max(roiStart[1], point[1]),
  ];
  drawRoi();
});
roiCanvas.addEventListener("pointerup", () => {
  roiStart = null;
});
roiCanvas.addEventListener("pointercancel", () => {
  roiStart = null;
});

async function saveRoi(roi) {
  try {
    const response = await fetch("/api/gripper-roi", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ roi_raw_xyxy: roi }),
      signal: AbortSignal.timeout(3000),
    });
    if (!response.ok) throw new Error(await response.text());
    byId("roi-feedback").textContent = roi
      ? "区域已保存并生效，请用夹爪内实物核验"
      : "区域已清除";
    byId("roi-dialog").close();
  } catch (error) {
    byId("roi-coordinates").textContent = `保存失败 · ${error.message}`;
  }
}

byId("edit-roi").addEventListener("click", () => {
  byId("roi-dialog").showModal();
  refreshRoi();
});
byId("close-roi").addEventListener("click", () => byId("roi-dialog").close());
byId("refresh-roi").addEventListener("click", refreshRoi);
byId("save-roi").addEventListener("click", () => saveRoi(pendingRoi));
byId("clear-roi").addEventListener("click", () => saveRoi(null));
for (const role of ["upper", "lower"]) {
  byId(`${role}-image`).addEventListener("error", () => stopStream(role));
}
setInterval(() => {
  byId("clock").textContent = new Date().toLocaleTimeString("zh-CN", {
    hour12: false,
  });
}, 1000);
poll();
