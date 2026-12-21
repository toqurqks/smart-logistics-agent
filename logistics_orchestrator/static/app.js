/* ==========================================================================
   agentic logistics — Clean Minimal Control Center JS
   ========================================================================== */

const STAGE_ORDER = [
  "IDLE",
  "DETECTING",
  "DOBOT_PICK_PLACE",
  "RAIL_TRANSFER",
  "SOARM_SORT",
  "TURTLEBOT_DELIVERY",
  "COMPLETED"
];

let lastActiveStage = null;
let visionStreamActive = false;
let visionPollTimer = null;

function setPill(el, variant, text) {
  if (!el) return;
  el.className = "pill" + (variant ? ` ${variant}` : "");
  el.innerHTML = "";
  const dot = document.createElement("span");
  dot.className = "dot";
  el.appendChild(dot);
  el.appendChild(document.createTextNode(text));
}

function showToast(msg, isError = false) {
  const el = document.getElementById("toast");
  el.textContent = msg;
  el.style.borderColor = isError ? "#dc2626" : "#0d9488";
  el.style.display = "block";
  clearTimeout(window._toastTimer);
  window._toastTimer = setTimeout(() => { el.style.display = "none"; }, 3000);
}

function switchTab(tabName) {
  document.querySelectorAll(".nav-tab").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.tab === tabName);
  });
  document.querySelectorAll(".tab-panel").forEach((panel) => {
    panel.classList.toggle("active", panel.id === `tab-${tabName}`);
  });
  if (tabName === "dobot") {
    refreshDobotPose();
    loadCalibrationStatus();
  }
}

function switchSubPane(subName) {
  document.querySelectorAll(".seg-btn").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.sub === subName);
  });
  document.querySelectorAll(".sub-pane").forEach((pane) => {
    pane.classList.toggle("active", pane.id === `sub-${subName}`);
  });
}

async function apiCall(url, method = "POST", body = null) {
  const opts = { method, headers: { "Content-Type": "application/json" } };
  if (body !== null) opts.body = JSON.stringify(body);
  try {
    const res = await fetch(url, opts);
    const data = await res.json().catch(() => ({}));
    if (!res.ok) {
      let detailMsg = `요청 실패 (${res.status})`;
      if (typeof data.detail === "string") {
        detailMsg = data.detail;
      } else if (Array.isArray(data.detail) && data.detail.length) {
        detailMsg = data.detail.map((e) => (e && e.msg) ? e.msg : JSON.stringify(e)).join(" / ");
      }
      showToast(detailMsg, true);
      return null;
    }
    return data;
  } catch (err) {
    showToast(`네트워크 오류: ${err.message}`, true);
    return null;
  }
}

// =========================================================================
// FSM Status, Stepper, Logs & History
// =========================================================================
function renderStatus(s) {
  if (!s) return;
  const badge = document.getElementById("stateBadge");
  const variant =
    s.state === "COMPLETED" ? "ok" :
    (s.state === "ERROR" || s.state === "ABORTED") ? "err" :
    s.state === "IDLE" ? "" : "run";
  setPill(badge, variant, s.state);

  document.getElementById("currentMessage").textContent = s.current_step_message || "대기 중";
  document.getElementById("activeJobMeta").textContent = s.active_job_id
    ? `${s.active_job_id} · ${s.target_color || "-"}`
    : "작업 없음";

  document.getElementById("turtlebotToggle").checked = Boolean(s.enable_turtlebot_step);

  if (STAGE_ORDER.includes(s.state)) {
    lastActiveStage = s.state === "IDLE" ? null : s.state;
  }

  const curIdx = STAGE_ORDER.indexOf(s.state);
  const isFault = s.state === "ERROR" || s.state === "ABORTED";
  document.querySelectorAll("#pipeline .step").forEach((el) => {
    const st = el.dataset.stage;
    const idx = STAGE_ORDER.indexOf(st);
    el.classList.remove("active", "done", "disabled", "error");
    if (st === "TURTLEBOT_DELIVERY" && !s.enable_turtlebot_step) {
      el.classList.add("disabled");
    }
    if (isFault && st === lastActiveStage) {
      el.classList.add("error");
    } else if (st === s.state) {
      el.classList.add("active");
    } else if (curIdx > 0 && idx > 0 && idx < curIdx) {
      if (!(st === "TURTLEBOT_DELIVERY" && !s.enable_turtlebot_step)) {
        el.classList.add("done");
      }
    }
  });

  // Adapter mode pills (in Settings tab + System Architecture live badges)
  const pills = document.getElementById("adapterPills");
  if (pills) {
    pills.innerHTML = "";
    Object.entries(s.adapter_modes || {}).forEach(([dev, mode]) => {
      const span = document.createElement("span");
      setPill(span, mode !== "mock" ? "ok" : "", `${dev}: ${mode.toUpperCase()}`);
      pills.appendChild(span);
    });
  }
  Object.entries(s.adapter_modes || {}).forEach(([dev, mode]) => {
    const archPill = document.getElementById(`arch-mode-${dev}`);
    if (archPill) {
      setPill(archPill, mode !== "mock" ? "ok" : "", mode.toUpperCase());
    }
  });

  // Coordinates sub-pane
  const camBox = document.getElementById("cameraPoseBox");
  if (s.camera_pose) {
    const p = s.camera_pose;
    camBox.textContent =
      `X: ${p.x >= 0 ? "+" : ""}${p.x.toFixed(4)} m\n` +
      `Y: ${p.y >= 0 ? "+" : ""}${p.y.toFixed(4)} m\n` +
      `Z: ${p.z.toFixed(4)} m`;
  } else {
    camBox.textContent = "감지 데이터 없음";
  }

  const dobBox = document.getElementById("dobotPoseBox");
  if (s.dobot_pose) {
    const p = s.dobot_pose;
    const mm = s.dobot_pose_mm;
    dobBox.textContent = mm
      ? `X: ${mm.x_mm} mm\nY: ${mm.y_mm} mm\nZ: ${mm.z_mm} mm`
      : `(${p.x.toFixed(4)}, ${p.y.toFixed(4)}, ${p.z.toFixed(4)}) m`;
  } else {
    dobBox.textContent = "변환 데이터 없음";
  }
}

function appendLog(log) {
  const box = document.getElementById("logBox");
  const div = document.createElement("div");
  div.className = `log-line lvl-${log.level || "INFO"}`;

  const tsSpan = document.createElement("span");
  tsSpan.className = "log-ts";
  const ts = (log.timestamp || "").split("T")[1]?.slice(0, 8) || "";
  tsSpan.textContent = ts;

  const stageSpan = document.createElement("span");
  stageSpan.className = "log-stage";
  stageSpan.textContent = `[${log.stage || "SYS"}]`;

  const msgSpan = document.createElement("span");
  msgSpan.textContent = log.message || "";

  div.appendChild(tsSpan);
  div.appendChild(stageSpan);
  div.appendChild(msgSpan);
  box.appendChild(div);
  box.scrollTop = box.scrollHeight;
}

function renderHistory(items) {
  const body = document.getElementById("historyBody");
  body.innerHTML = "";
  if (!items || !items.length) {
    const tr = document.createElement("tr");
    const td = document.createElement("td");
    td.colSpan = 5;
    td.style.color = "var(--muted)";
    td.textContent = "완료된 작업이 없습니다.";
    tr.appendChild(td);
    body.appendChild(tr);
    return;
  }

  items.forEach((r) => {
    const tr = document.createElement("tr");

    const tdId = document.createElement("td");
    tdId.style.fontFamily = "var(--font-mono)";
    tdId.textContent = r.job_id || "-";

    const tdSrc = document.createElement("td");
    tdSrc.textContent = r.source === "llm" ? "LLM" : "수동";

    const tdCol = document.createElement("td");
    tdCol.textContent = r.target_color || "-";

    const tdRes = document.createElement("td");
    const badge = document.createElement("span");
    setPill(badge, r.final_state === "COMPLETED" ? "ok" : "err", r.final_state || "-");
    badge.style.padding = "2px 8px";
    badge.style.fontSize = "11px";
    tdRes.appendChild(badge);

    const tdDur = document.createElement("td");
    tdDur.style.fontFamily = "var(--font-mono)";
    tdDur.textContent = r.duration_sec != null ? `${r.duration_sec}s` : "-";

    tr.appendChild(tdId);
    tr.appendChild(tdSrc);
    tr.appendChild(tdCol);
    tr.appendChild(tdRes);
    tr.appendChild(tdDur);
    body.appendChild(tr);
  });
}

function clearLogs() {
  document.getElementById("logBox").innerHTML = "";
}

// =========================================================================
// Workflow & Simulation Actions
// =========================================================================
async function triggerManual(color) {
  const qty = parseInt(document.getElementById("manualQty").value || "1", 10);
  const s = await apiCall("/api/v1/workflow/manual-trigger", "POST", {
    target_color: color,
    quantity: qty
  });
  if (!s) return;
  renderStatus(s);
  showToast(`공정 시작 (${color}, ${qty}회)`);
}

async function abortWorkflow() {
  const s = await apiCall("/api/v1/workflow/abort", "POST");
  if (!s) return;
  renderStatus(s);
  showToast("비상 정지를 전송했습니다.", true);
}

async function resetWorkflow() {
  const s = await apiCall("/api/v1/workflow/reset", "POST");
  if (!s) return;
  renderStatus(s);
  showToast("IDLE 상태로 초기화했습니다.");
}

async function toggleTurtlebot(enabled) {
  const s = await apiCall("/api/v1/config", "PATCH", { enable_turtlebot_step: enabled });
  if (!s) return;
  renderStatus(s);
  showToast(`TurtleBot 단계 ${enabled ? "ON" : "OFF"}`);
}

function fillLlmSample(type) {
  const el = document.getElementById("llmJsonInput");
  if (type === "RED") {
    el.value = JSON.stringify({
      action: "start_workflow",
      target_color: "빨간 블록",
      quantity: 1,
      raw_text: "빨간 블록 분류해서 옮겨줘"
    }, null, 2);
  } else if (type === "BLUE") {
    el.value = JSON.stringify({
      action: "start_workflow",
      target_color: "상품B",
      quantity: 1,
      raw_text: "파란색 상품 B 옮겨줘"
    }, null, 2);
  } else if (type === "ABORT") {
    el.value = JSON.stringify({
      action: "abort",
      target_color: "ALL",
      raw_text: "당장 멈춰"
    }, null, 2);
  }
}

async function sendLlmJson() {
  let parsed;
  try {
    parsed = JSON.parse(document.getElementById("llmJsonInput").value);
  } catch (e) {
    showToast("JSON 형식 오류: " + e.message, true);
    return;
  }
  const s = await apiCall("/api/v1/workflow/llm-trigger", "POST", parsed);
  if (!s) return;
  renderStatus(s);
  showToast("LLM JSON 전송 완료");
}

async function loadMockConfig() {
  const cfg = await apiCall("/api/v1/mock/config", "GET");
  if (!cfg) return;
  document.getElementById("mockDelay").value = cfg.step_delay_sec;
  document.getElementById("mockFailStage").value = cfg.fail_stage || "";
  document.getElementById("mockCamX").value = cfg.override_camera_x;
  document.getElementById("mockCamY").value = cfg.override_camera_y;
  document.getElementById("mockCamZ").value = cfg.override_camera_z;
}

async function saveMockConfig() {
  const failVal = document.getElementById("mockFailStage").value;
  const res = await apiCall("/api/v1/mock/config", "PATCH", {
    step_delay_sec: parseFloat(document.getElementById("mockDelay").value || "1.0"),
    fail_stage: failVal || null,
    override_camera_x: parseFloat(document.getElementById("mockCamX").value || "0.05"),
    override_camera_y: parseFloat(document.getElementById("mockCamY").value || "-0.03"),
    override_camera_z: parseFloat(document.getElementById("mockCamZ").value || "0.45")
  });
  if (!res) return;
  showToast("Mock 설정 적용 완료");
}

// =========================================================================
// Vision Monitor
// =========================================================================
function getVisionQueryParams() {
  const target = document.getElementById("visionTargetFilter").value || "ALL";
  const showDepth = document.getElementById("visionShowDepth").checked;
  return `target_color=${encodeURIComponent(target)}&show_depth=${showDepth}`;
}

function renderDetectedObjects(data) {
  if (!data) return;
  const count = data.count || 0;
  document.getElementById("visionMeta").textContent =
    `${(data.adapter_mode || "").toUpperCase()} · 탐지 ${count}개`;

  const listEl = document.getElementById("visionDetList");
  listEl.innerHTML = "";

  if (!data.objects || !data.objects.length) {
    const empty = document.createElement("div");
    empty.className = "det-row";
    empty.style.color = "var(--muted)";
    empty.textContent = data.message || "탐지된 물체가 없습니다.";
    listEl.appendChild(empty);
    return;
  }

  data.objects.forEach((obj) => {
    const row = document.createElement("div");
    const cls =
      obj.color_label === "RED" ? "det-red" :
      obj.color_label === "BLUE" ? "det-blue" : "det-unknown";
    row.className = `det-row ${cls}`;

    const left = document.createElement("div");
    const strong = document.createElement("strong");
    strong.textContent = `${obj.color_label}`;
    const meta = document.createElement("span");
    meta.className = "sub";
    meta.style.marginLeft = "8px";
    meta.textContent = `${obj.class_name} · ${(obj.confidence * 100).toFixed(0)}%`;
    left.appendChild(strong);
    left.appendChild(meta);

    const mid = document.createElement("span");
    mid.className = "det-mono";
    const dm = obj.dobot_pose_mm;
    const cp = obj.camera_pose;
    mid.textContent = dm
      ? `Dobot (${dm.x_mm}, ${dm.y_mm}, ${dm.z_mm}) mm`
      : `Cam (${cp.x.toFixed(3)}, ${cp.y.toFixed(3)}, ${cp.z.toFixed(3)}) m`;

    const badge = document.createElement("span");
    setPill(badge, obj.in_workspace ? "ok" : "warn", obj.in_workspace ? "안전" : "범위초과");
    badge.style.padding = "2px 8px";
    badge.style.fontSize = "11px";

    row.appendChild(left);
    row.appendChild(mid);
    row.appendChild(badge);
    listEl.appendChild(row);
  });
}

async function fetchVisionDetections(refresh = true) {
  const target = document.getElementById("visionTargetFilter").value || "ALL";
  const data = await apiCall(
    `/api/v1/vision/detections?target_color=${encodeURIComponent(target)}&refresh=${refresh}`,
    "GET"
  );
  if (data) renderDetectedObjects(data);
}

async function refreshVisionOnce() {
  const img = document.getElementById("visionPreviewImg");
  if (!visionStreamActive) {
    img.src = `/api/v1/vision/snapshot.jpg?${getVisionQueryParams()}&t=${Date.now()}`;
  }
  await fetchVisionDetections(true);
}

function applyVisionStreamSrc() {
  const img = document.getElementById("visionPreviewImg");
  if (visionStreamActive) {
    img.src = `/api/v1/vision/stream?${getVisionQueryParams()}&fps=6&t=${Date.now()}`;
  } else {
    img.src = `/api/v1/vision/snapshot.jpg?${getVisionQueryParams()}&t=${Date.now()}`;
  }
}

function toggleVisionStream() {
  visionStreamActive = !visionStreamActive;
  const btn = document.getElementById("visionStreamBtn");
  if (visionStreamActive) {
    btn.textContent = "⏹ 스트림 중지";
    btn.className = "btn-danger btn-sm";
    applyVisionStreamSrc();
    clearInterval(visionPollTimer);
    visionPollTimer = setInterval(() => fetchVisionDetections(false), 800);
  } else {
    btn.textContent = "▶ 스트림 시작";
    btn.className = "btn-teal btn-sm";
    clearInterval(visionPollTimer);
    visionPollTimer = null;
    applyVisionStreamSrc();
  }
}

function onVisionFilterChange() {
  applyVisionStreamSrc();
  fetchVisionDetections(!visionStreamActive);
}

async function loadVisionConfig() {
  const cfg = await apiCall("/api/v1/vision/config", "GET");
  if (!cfg) return;
  document.getElementById("visionDetectorMode").value = cfg.detector_mode || "hybrid";
  document.getElementById("visionShowDepth").checked = Boolean(cfg.show_depth);
  if (cfg.roi_xyxy && cfg.roi_xyxy.length === 4) {
    document.getElementById("roiX1").value = cfg.roi_xyxy[0];
    document.getElementById("roiY1").value = cfg.roi_xyxy[1];
    document.getElementById("roiX2").value = cfg.roi_xyxy[2];
    document.getElementById("roiY2").value = cfg.roi_xyxy[3];
  }
}

async function saveVisionConfig() {
  const x1 = document.getElementById("roiX1").value;
  const y1 = document.getElementById("roiY1").value;
  const x2 = document.getElementById("roiX2").value;
  const y2 = document.getElementById("roiY2").value;

  const payload = {
    detector_mode: document.getElementById("visionDetectorMode").value,
    show_depth: document.getElementById("visionShowDepth").checked,
  };
  if (x1 !== "" && y1 !== "" && x2 !== "" && y2 !== "") {
    payload.roi_xyxy = [parseInt(x1, 10), parseInt(y1, 10), parseInt(x2, 10), parseInt(y2, 10)];
  }
  const updated = await apiCall("/api/v1/vision/config", "PATCH", payload);
  if (!updated) return;
  applyVisionStreamSrc();
  await fetchVisionDetections(!visionStreamActive);
  showToast("카메라 설정 적용 완료");
}

async function clearVisionRoi() {
  ["roiX1", "roiY1", "roiX2", "roiY2"].forEach((id) => {
    document.getElementById(id).value = "";
  });
  const updated = await apiCall("/api/v1/vision/config", "PATCH", { roi_xyxy: [] });
  if (!updated) return;
  applyVisionStreamSrc();
  await fetchVisionDetections(!visionStreamActive);
  showToast("ROI 해제 완료");
}

// =========================================================================
// Dobot Magician & Calibration
// =========================================================================
function addCalibrationRow(pt = null) {
  const tbody = document.getElementById("calibPointsBody");
  const idx = tbody.children.length + 1;
  const tr = document.createElement("tr");
  const vals = pt || {
    label: `P${idx}`,
    cam_x_m: "",
    cam_y_m: "",
    cam_z_m: "",
    dobot_x_mm: "",
    dobot_y_mm: "",
    dobot_z_mm: "",
  };
  const fields = [
    ["label", "text", vals.label ?? `P${idx}`],
    ["cam_x_m", "number", vals.cam_x_m ?? ""],
    ["cam_y_m", "number", vals.cam_y_m ?? ""],
    ["cam_z_m", "number", vals.cam_z_m ?? ""],
    ["dobot_x_mm", "number", vals.dobot_x_mm ?? ""],
    ["dobot_y_mm", "number", vals.dobot_y_mm ?? ""],
    ["dobot_z_mm", "number", vals.dobot_z_mm ?? ""],
  ];
  fields.forEach(([key, type, val]) => {
    const td = document.createElement("td");
    const input = document.createElement("input");
    input.type = type;
    if (type === "number") input.step = "any";
    input.dataset.key = key;
    input.value = val;
    td.appendChild(input);
    tr.appendChild(td);
  });
  const tdDel = document.createElement("td");
  const delBtn = document.createElement("button");
  delBtn.className = "btn-ghost btn-sm";
  delBtn.style.padding = "2px 7px";
  delBtn.textContent = "×";
  delBtn.onclick = () => tr.remove();
  tdDel.appendChild(delBtn);
  tr.appendChild(tdDel);
  tbody.appendChild(tr);
}

async function refreshDobotPose() {
  const el = document.getElementById("dobotLivePoseText");
  const res = await apiCall("/api/v1/dobot/pose", "GET");
  if (!res) return null;
  if (!res.connected) {
    el.className = "pose-mono warn";
    el.textContent = `미연결 (${res.mode})`;
    return null;
  }
  el.className = "pose-mono";
  el.textContent = `X ${res.x_mm} · Y ${res.y_mm} · Z ${res.z_mm} mm (${res.port || res.mode})`;
  return res;
}

async function homeDobot() {
  showToast("Dobot HOME 복귀 중...");
  const res = await apiCall("/api/v1/dobot/home", "POST");
  if (!res) return;
  await refreshDobotPose();
  showToast("Dobot HOME 완료");
}

async function setDobotSuction(active) {
  const res = await apiCall("/api/v1/dobot/suction", "POST", { active });
  if (!res) return;
  showToast(`흡착컵 ${active ? "ON" : "OFF"}`);
}

async function captureCalibrationPoint(color, withDobotPose = true) {
  const data = await apiCall(`/api/v1/vision/detections?target_color=${encodeURIComponent(color)}&refresh=true`, "GET");
  if (!data || !data.objects || !data.objects.length) {
    showToast(`${color} 블록이 감지되지 않았습니다.`, true);
    return;
  }
  const p = data.objects[0].camera_pose;
  const dobPose = withDobotPose ? await refreshDobotPose() : null;
  const idx = document.getElementById("calibPointsBody").children.length + 1;
  addCalibrationRow({
    label: `P${idx}_${color}`,
    cam_x_m: p.x.toFixed(4),
    cam_y_m: p.y.toFixed(4),
    cam_z_m: p.z.toFixed(4),
    dobot_x_mm: dobPose ? dobPose.x_mm.toFixed(2) : "",
    dobot_y_mm: dobPose ? dobPose.y_mm.toFixed(2) : "",
    dobot_z_mm: dobPose ? dobPose.z_mm.toFixed(2) : "",
  });
  showToast(`${color} 기준점 추가됨`);
}

function renderCalibrationStatus(st) {
  if (!st) return;
  const pill = document.getElementById("calibStatusPill");
  const box = document.getElementById("calibResultBox");
  if (st.is_calibrated) {
    setPill(pill, "ok", `보정 완료 · RMSE ${st.rmse_mm ?? "-"}mm`);
    box.textContent = `RMSE ${st.rmse_mm}mm · 최대 ${st.max_error_mm}mm`;
  } else {
    setPill(pill, "warn", "미보정 (더미 행렬)");
    box.textContent = "기준점 4~6점 측정 필요";
  }

  if (Array.isArray(st.fine_offset_mm) && st.fine_offset_mm.length === 3) {
    document.getElementById("tuneDx").value = st.fine_offset_mm[0];
    document.getElementById("tuneDy").value = st.fine_offset_mm[1];
    document.getElementById("tuneDz").value = st.fine_offset_mm[2];
  }
  document.getElementById("tuneApproach").value = st.approach_height_mm ?? 85;
  document.getElementById("tuneHover").value = st.hover_test_offset_mm ?? 0;

  const tbody = document.getElementById("calibPointsBody");
  if (tbody.children.length === 0 && Array.isArray(st.points) && st.points.length > 0) {
    st.points.forEach((pt) => addCalibrationRow(pt));
  }
}

async function loadCalibrationStatus() {
  const st = await apiCall("/api/v1/calibration", "GET");
  if (st) renderCalibrationStatus(st);
}

async function solveCalibration() {
  const rows = Array.from(document.querySelectorAll("#calibPointsBody tr"));
  const points = [];
  for (const tr of rows) {
    const getVal = (k) => tr.querySelector(`input[data-key="${k}"]`).value.trim();
    const cx = parseFloat(getVal("cam_x_m"));
    const cy = parseFloat(getVal("cam_y_m"));
    const cz = parseFloat(getVal("cam_z_m"));
    const dx = parseFloat(getVal("dobot_x_mm"));
    const dy = parseFloat(getVal("dobot_y_mm"));
    const dz = parseFloat(getVal("dobot_z_mm"));
    if ([cx, cy, cz, dx, dy, dz].some((v) => Number.isNaN(v))) {
      showToast("모든 기준점 숫자를 입력해 주세요.", true);
      return;
    }
    points.push({
      label: getVal("label") || `P${points.length + 1}`,
      cam_x_m: cx,
      cam_y_m: cy,
      cam_z_m: cz,
      dobot_x_mm: dx,
      dobot_y_mm: dy,
      dobot_z_mm: dz,
    });
  }
  if (points.length < 3) {
    showToast("최소 3개 이상 기준점이 필요합니다.", true);
    return;
  }
  const res = await apiCall("/api/v1/calibration/solve", "POST", { points, persist: true });
  if (!res) return;
  renderCalibrationStatus(res);
  await fetchVisionDetections(false);
  showToast(`캘리브레이션 완료 (RMSE ${res.rmse_mm}mm)`);
}

async function applyCalibrationTuning() {
  const payload = {
    fine_offset_mm: [
      parseFloat(document.getElementById("tuneDx").value || "0"),
      parseFloat(document.getElementById("tuneDy").value || "0"),
      parseFloat(document.getElementById("tuneDz").value || "0"),
    ],
    approach_height_mm: parseFloat(document.getElementById("tuneApproach").value || "85"),
    hover_test_offset_mm: parseFloat(document.getElementById("tuneHover").value || "0"),
    persist: true,
  };
  const res = await apiCall("/api/v1/calibration/tuning", "PATCH", payload);
  if (!res) return;
  renderCalibrationStatus(res);
  showToast("보정값 저장 완료");
}

async function setHoverPreset(valMm) {
  document.getElementById("tuneHover").value = valMm;
  await applyCalibrationTuning();
}

function renderPickPlanResponse(res) {
  const summaryEl = document.getElementById("pickPlanSummaryVal");
  const tbody = document.getElementById("pickPlanBody");
  const warnEl = document.getElementById("pickPlanWarnings");

  tbody.innerHTML = "";
  if (!res.detected || !res.dobot_pick_pose_mm) {
    summaryEl.textContent = `탐지 실패: ${res.message || "목표 물체 없음"}`;
    const tr = document.createElement("tr");
    const td = document.createElement("td");
    td.colSpan = 4;
    td.style.color = "var(--muted)";
    td.textContent = "생성된 경로가 없습니다.";
    tr.appendChild(td);
    tbody.appendChild(tr);
  } else {
    const mm = res.dobot_pick_pose_mm;
    summaryEl.textContent =
      `${res.color_label} · X=${mm.x_mm}, Y=${mm.y_mm}, Z=${mm.z_mm} mm (${res.in_workspace ? "안전영역 OK" : "범위 초과"})`;

    (res.waypoints || []).forEach((wp) => {
      const tr = document.createElement("tr");
      const tdStep = document.createElement("td");
      tdStep.textContent = String(wp.step);

      const tdMotion = document.createElement("td");
      tdMotion.className =
        wp.motion === "MoveJ" ? "wp-motion-j" :
        wp.motion === "MoveL" ? "wp-motion-l" : "wp-motion-io";
      tdMotion.textContent = wp.motion;

      const tdCmd = document.createElement("td");
      tdCmd.style.fontFamily = "var(--font-mono)";
      tdCmd.textContent = wp.command;

      const tdNote = document.createElement("td");
      tdNote.textContent = wp.note;

      tr.appendChild(tdStep);
      tr.appendChild(tdMotion);
      tr.appendChild(tdCmd);
      tr.appendChild(tdNote);
      tbody.appendChild(tr);
    });
  }

  if (res.warnings && res.warnings.length) {
    warnEl.style.display = "block";
    warnEl.textContent = res.warnings.join("\n");
  } else {
    warnEl.style.display = "none";
  }
}

async function generatePickPlan(targetColor) {
  const res = await apiCall("/api/v1/dobot/plan-pick", "POST", {
    target_color: targetColor,
    include_place_sequence: true,
    use_stable_detection: !visionStreamActive,
  });
  if (!res) return;
  renderPickPlanResponse(res);
  showToast(`${targetColor} 경로 계산 완료`);
}

async function executeDobotPick(targetColor) {
  const execMode = document.getElementById("dobotExecMode").value || "hover_only";
  showToast(`Dobot ${targetColor} 이동 중...`);
  const res = await apiCall("/api/v1/dobot/execute-pick", "POST", {
    target_color: targetColor,
    execution_mode: execMode,
    use_stable_detection: !visionStreamActive,
  });
  if (!res) return;
  if (res.plan) renderPickPlanResponse(res.plan);
  await refreshDobotPose();
  showToast(res.message || "이동 완료", !res.success);
}

async function copyArchCmd(preId) {
  const el = document.getElementById(preId);
  if (!el) return;
  try {
    await navigator.clipboard.writeText(el.textContent || "");
    showToast("실행 명령어를 복사했습니다.");
  } catch (err) {
    showToast("복사 실패 — 직접 드래그해서 복사해 주세요.", true);
  }
}

// =========================================================================
// WebSocket
// =========================================================================
function connectWs() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const ws = new WebSocket(`${proto}://${location.host}/ws/status`);
  const wsBadge = document.getElementById("wsBadge");

  ws.onopen = () => setPill(wsBadge, "ok", "연결됨");
  ws.onmessage = (ev) => {
    let data;
    try {
      data = JSON.parse(ev.data);
    } catch (_err) {
      return;
    }
    if (data.type === "snapshot") {
      renderStatus(data.status);
      clearLogs();
      (data.logs || []).forEach(appendLog);
      renderHistory(data.history || []);
    } else if (data.type === "log") {
      renderStatus(data.status);
      appendLog(data.log);
      if (data.log && data.log.stage === "DETECTING" && !visionStreamActive) {
        fetchVisionDetections(false);
        document.getElementById("visionPreviewImg").src =
          `/api/v1/vision/snapshot.jpg?${getVisionQueryParams()}&refresh=false&t=${Date.now()}`;
      }
    } else if (data.type === "history_update") {
      renderStatus(data.status);
      renderHistory(data.history || []);
    }
  };
  ws.onerror = () => {
    setPill(wsBadge, "warn", "연결 오류");
  };
  ws.onclose = () => {
    setPill(wsBadge, "warn", "재연결 중");
    setTimeout(connectWs, 2000);
  };
}

// Init
loadMockConfig();
loadCalibrationStatus();
refreshDobotPose();
loadVisionConfig().then(() => refreshVisionOnce());
connectWs();
