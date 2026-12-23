<script setup>
import { computed, onMounted, onUnmounted, ref } from "vue";

const activeTab = ref("ops");
const health = ref({
  db_connected: false,
  ot_bridge_online: false,
  ot_last_telemetry_age_ms: null,
  gms_configured: false,
  models: { track_a: "", track_b: "" },
});

const sseConnected = ref(false);
const snapshot = ref(null);
const lastAlert = ref(null);
const cmdStatus = ref("");
const ttsEnabled = ref(false);
const includeDev = ref(true);

const orderSeq = ref(1);
const makeRunId = (seq) => {
  const d = new Date();
  const ymd = `${d.getFullYear()}${String(d.getMonth() + 1).padStart(2, "0")}${String(d.getDate()).padStart(2, "0")}`;
  return `${ymd}_demo_${String(seq).padStart(4, "0")}`;
};

const orderForm = ref({
  run_id: makeRunId(1),
  target_part_type: "608ZZ",
  tray_capacity: 6,
  exp_tag: "dev_test",
  jig_ver: "v0_raw",
});

const workOrders = ref([]);
const runs = ref([]);
const events = ref([]);
const eventFailOnly = ref(false);
const selectedRunFilter = ref("");
const runsSortBy = ref("recorded_at_desc");
const experiments = ref([]);
const compareFilter = ref({
  baseline_exp_tag: "dev_test",
  baseline_jig_ver: "",
  target_exp_tag: "",
  target_jig_ver: "",
});
const compareResult = ref(null);

const aiDiag = ref(null);
const aiHealth = ref(null);
const healthExpTag = ref("");
const aiQuestion = ref("최근 도킹 오차와 병목 대기 시간을 요약해줘");
const aiQueryRes = ref(null);
const aiReportRes = ref(null);
const copyNotice = ref("");
const busyAction = ref(false);
const busyAi = ref(false);
const recoveryForm = ref({
  action_category: "DIFFUSER_ADJUST",
  operator_note: "",
  root_cause: "",
  sop_update_needed: false,
  sop_draft: "",
});

function buildResolutionPayload(defaultNote) {
  const f = recoveryForm.value;
  return {
    fail_code: snapshot.value?.last_fail_code || lastAlert.value?.fail_code || null,
    action_category: f.action_category || "OTHER",
    operator_note: (f.operator_note || "").trim() || defaultNote,
    root_cause: (f.root_cause || "").trim(),
    sop_update_needed: Boolean(f.sop_update_needed),
    sop_draft: f.sop_update_needed ? (f.sop_draft || "").trim() : "",
  };
}

const QUERY_PRESETS = [
  { label: "최대 도킹 오차 Run", q: "도킹 오차가 가장 큰 run_id와 위치·각도 오차 수치를 정확히 알려줘." },
  { label: "2-Slot 대기 병목", q: "2-Slot 교대 중 handover_wait_ms 대기가 발생한 사이클과 병목 비율을 알려줘." },
  { label: "품번별 양품/NG", q: "저장된 실험별 OK/NG 비율과 최근 fail_code 발생 내역을 요약해줘." },
  { label: "Baseline 전후 비교", q: "현재 데이터 기준으로 개선 전후 핵심 지표 변화를 수치로 비교해줘." },
];

let evtSource = null;
let healthTimer = null;
let dbRefreshQueued = false;

function bumpRunId(currentId) {
  const match = /^(.*?)(\d+)$/.exec(currentId);
  if (match) {
    const num = String(Number(match[2]) + 1).padStart(match[2].length, "0");
    return `${match[1]}${num}`;
  }
  orderSeq.value += 1;
  return makeRunId(orderSeq.value);
}

function speakText(text) {
  if (!ttsEnabled.value || !text || typeof window === "undefined" || !("speechSynthesis" in window)) {
    return;
  }
  window.speechSynthesis.cancel();
  const utter = new SpeechSynthesisUtterance(text);
  utter.lang = "ko-KR";
  window.speechSynthesis.speak(utter);
}

async function apiJson(url, options = {}) {
  const res = await fetch(url, {
    headers: { "Content-Type": "application/json", ...(options.headers || {}) },
    ...options,
  });
  const text = await res.text();
  let data = {};
  try {
    data = text ? JSON.parse(text) : {};
  } catch {
    data = { detail: text };
  }
  if (!res.ok) {
    throw new Error(data.detail || `HTTP ${res.status}`);
  }
  return data;
}

async function refreshHealth() {
  try {
    const prevDb = health.value.db_connected;
    health.value = await apiJson("/api/health");
    if (!prevDb && health.value.db_connected) {
      await refreshDbViews();
    }
  } catch {
    /* keep last health */
  }
}

async function refreshDbViews() {
  if (!health.value.db_connected) return;
  try {
    const rQs = new URLSearchParams({
      include_dev: includeDev.value ? "true" : "false",
      sort_by: runsSortBy.value,
      limit: "40",
    });
    if (selectedRunFilter.value) rQs.set("run_id", selectedRunFilter.value);

    const eQs = new URLSearchParams({ limit: "40" });
    if (eventFailOnly.value) eQs.set("fail_code_only", "true");
    if (selectedRunFilter.value) eQs.set("run_id", selectedRunFilter.value);

    const [woData, rData, eData, expData] = await Promise.all([
      apiJson("/api/work-orders?limit=6"),
      apiJson(`/api/runs?${rQs.toString()}`),
      apiJson(`/api/events?${eQs.toString()}`),
      apiJson("/api/analytics/experiments"),
    ]);
    workOrders.value = woData.items || [];
    runs.value = rData.items || [];
    events.value = eData.items || [];
    experiments.value = expData.items || [];

    if (experiments.value.length > 0 && !experiments.value.some((e) => e.exp_tag === compareFilter.value.baseline_exp_tag)) {
      compareFilter.value.baseline_exp_tag = experiments.value[0].exp_tag;
    }
    if (compareFilter.value.baseline_exp_tag) {
      const qs = new URLSearchParams({ baseline_exp_tag: compareFilter.value.baseline_exp_tag });
      if (compareFilter.value.baseline_jig_ver) qs.set("baseline_jig_ver", compareFilter.value.baseline_jig_ver);
      if (compareFilter.value.target_exp_tag) qs.set("target_exp_tag", compareFilter.value.target_exp_tag);
      if (compareFilter.value.target_jig_ver) qs.set("target_jig_ver", compareFilter.value.target_jig_ver);
      compareResult.value = await apiJson(`/api/analytics/compare?${qs.toString()}`);
    }
  } catch {
    /* transient DB downtime ignored gracefully */
  }
}

function scheduleDbRefresh() {
  if (dbRefreshQueued) return;
  dbRefreshQueued = true;
  setTimeout(async () => {
    dbRefreshQueued = false;
    await refreshDbViews();
  }, 250);
}

async function submitWorkOrder() {
  busyAction.value = true;
  cmdStatus.value = "";
  try {
    const payload = { ...orderForm.value, tray_capacity: Number(orderForm.value.tray_capacity) };
    const res = await apiJson("/api/work-orders", {
      method: "POST",
      body: JSON.stringify(payload),
    });
    cmdStatus.value = `작업지시 저장 (${res.run_id}) · OT 브리지=${res.bridge_synced ? "적용됨" : "대기"} (${res.bridge_message})`;
    orderForm.value.run_id = bumpRunId(orderForm.value.run_id);
    await refreshDbViews();
  } catch (err) {
    cmdStatus.value = `작업지시 오류: ${err.message}`;
  } finally {
    busyAction.value = false;
  }
}

async function sendOpCmd(command, targetFsm = "ALL", note = "", requireConfirm = false, extra = {}) {
  if (requireConfirm) {
    const promptText = typeof requireConfirm === "string"
      ? requireConfirm
      : `안전 확인: ${command}(${targetFsm}) 명령을 OT 제어기로 전송할까요?`;
    if (!window.confirm(promptText)) return;
  }
  busyAction.value = true;
  try {
    const payload = { command, target_fsm: targetFsm, operator_note: note, ...extra };
    const res = await apiJson("/api/operator-cmd", {
      method: "POST",
      body: JSON.stringify(payload),
    });
    cmdStatus.value = `${command}(${targetFsm}) -> ${res.accepted ? "수락" : "거절"}: ${res.message}`;
    if (res.accepted && ["CONFIRM_RECOVERY", "RESET_SLOT", "RESUME_RETURN"].includes(command)) {
      if (command === "CONFIRM_RECOVERY") lastAlert.value = null;
      recoveryForm.value.operator_note = "";
      recoveryForm.value.root_cause = "";
      recoveryForm.value.sop_update_needed = false;
      recoveryForm.value.sop_draft = "";
    }
  } catch (err) {
    cmdStatus.value = `명령 실패(${command}): ${err.message}`;
  } finally {
    busyAction.value = false;
  }
}

async function runDiagnose(failCode = null, runId = null) {
  const fc = failCode || snapshot.value?.last_fail_code || "NONE";
  const rid = runId || snapshot.value?.run_id || null;
  busyAi.value = true;
  try {
    aiDiag.value = await apiJson("/api/agent/diagnose", {
      method: "POST",
      body: JSON.stringify({ run_id: rid, fail_code: fc, window_events: 15 }),
    });
    if (fc !== "NONE") speakText(aiDiag.value.tts_text);
  } catch (err) {
    cmdStatus.value = `AI 진단 오류: ${err.message}`;
  } finally {
    busyAi.value = false;
  }
}

async function runHealthBrief() {
  busyAi.value = true;
  try {
    aiHealth.value = await apiJson("/api/agent/health-brief", {
      method: "POST",
      body: JSON.stringify({
        exp_tag: healthExpTag.value || null,
        recent_batches: 12,
      }),
    });
  } catch (err) {
    cmdStatus.value = `병목 진단 오류: ${err.message}`;
  } finally {
    busyAi.value = false;
  }
}

async function runAgentQuery(presetQuestion = null) {
  if (typeof presetQuestion === "string" && presetQuestion.trim()) {
    aiQuestion.value = presetQuestion;
  }
  if (!aiQuestion.value.trim()) return;
  busyAi.value = true;
  try {
    aiQueryRes.value = await apiJson("/api/agent/query", {
      method: "POST",
      body: JSON.stringify({ question: aiQuestion.value, run_id: selectedRunFilter.value || null }),
    });
  } catch (err) {
    cmdStatus.value = `AI 질의 오류: ${err.message}`;
  } finally {
    busyAi.value = false;
  }
}

function escHtml(s) {
  return String(s ?? "")
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;")
    .replace(/'/g, "&#39;");
}

function renderInlineMd(text) {
  return escHtml(text)
    .replace(/`([^`]+)`/g, "<code>$1</code>")
    .replace(/\*\*([^*]+)\*\*/g, "<strong>$1</strong>")
    .replace(/\*([^*\n]+)\*/g, "<em>$1</em>");
}

function renderMarkdown(md) {
  const lines = String(md ?? "").replace(/\r\n/g, "\n").split("\n");
  const out = [];
  let inList = false;
  let inTable = false;
  let tableHeaderDone = false;

  const closeList = () => {
    if (inList) { out.push("</ul>"); inList = false; }
  };
  const closeTable = () => {
    if (inTable) { out.push("</tbody></table></div>"); inTable = false; tableHeaderDone = false; }
  };

  for (let i = 0; i < lines.length; i++) {
    const line = lines[i].trim();
    if (!line) {
      closeList();
      closeTable();
      continue;
    }
    if (line.startsWith("|") && line.endsWith("|")) {
      closeList();
      const cells = line.slice(1, -1).split("|").map((c) => c.trim());
      const isSep = cells.every((c) => /^:?-{2,}:?$/.test(c));
      if (isSep) {
        if (inTable && !tableHeaderDone) {
          out.push("</thead><tbody>");
          tableHeaderDone = true;
        }
        continue;
      }
      if (!inTable) {
        out.push('<div class="md-table-wrap"><table><thead>');
        out.push("<tr>" + cells.map((c) => `<th>${renderInlineMd(c)}</th>`).join("") + "</tr>");
        inTable = true;
        tableHeaderDone = false;
      } else {
        if (!tableHeaderDone) { out.push("</thead><tbody>"); tableHeaderDone = true; }
        out.push("<tr>" + cells.map((c) => `<td>${renderInlineMd(c)}</td>`).join("") + "</tr>");
      }
      continue;
    } else {
      closeTable();
    }
    if (/^-{3,}$/.test(line)) {
      closeList();
      out.push("<hr />");
      continue;
    }
    const h = line.match(/^(#{1,4})\s+(.*)$/);
    if (h) {
      closeList();
      out.push(`<h${h[1].length}>${renderInlineMd(h[2])}</h${h[1].length}>`);
      continue;
    }
    const li = line.match(/^[-*]\s+(.*)$/) || line.match(/^\d+\.\s+(.*)$/);
    if (li) {
      if (!inList) { out.push("<ul>"); inList = true; }
      out.push(`<li>${renderInlineMd(li[1])}</li>`);
      continue;
    }
    closeList();
    out.push(`<p>${renderInlineMd(line)}</p>`);
  }
  closeList();
  closeTable();
  return out.join("");
}

async function runAgentReport() {
  busyAi.value = true;
  copyNotice.value = "";
  try {
    aiReportRes.value = await apiJson("/api/agent/report", {
      method: "POST",
      body: JSON.stringify({
        baseline_exp_tag: compareFilter.value.baseline_exp_tag || "dev_test",
        baseline_jig_ver: compareFilter.value.baseline_jig_ver || null,
        target_exp_tag: compareFilter.value.target_exp_tag || null,
        target_jig_ver: compareFilter.value.target_jig_ver || null,
      }),
    });
  } catch (err) {
    cmdStatus.value = `리포트 생성 오류: ${err.message}`;
  } finally {
    busyAi.value = false;
  }
}

async function copyReportMarkdown() {
  if (!aiReportRes.value?.markdown) return;
  try {
    await navigator.clipboard.writeText(aiReportRes.value.markdown);
    copyNotice.value = "클립보드 복사 완료";
  } catch {
    copyNotice.value = "복사 권한 없음 (수동 선택 복사)";
  }
}

function downloadReportMarkdown() {
  if (!aiReportRes.value?.markdown) return;
  const blob = new Blob([aiReportRes.value.markdown], { type: "text/markdown;charset=utf-8" });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = `${compareFilter.value.baseline_exp_tag || "bearing"}_report.md`;
  a.click();
  URL.revokeObjectURL(url);
}

function selectRunFilter(runId) {
  selectedRunFilter.value = selectedRunFilter.value === runId ? "" : runId;
  refreshDbViews();
}

function setBaselineExp(exp) {
  compareFilter.value.baseline_exp_tag = exp.exp_tag;
  compareFilter.value.baseline_jig_ver = exp.jig_ver;
  refreshDbViews();
}

function setTargetExp(exp) {
  compareFilter.value.target_exp_tag = exp.exp_tag;
  compareFilter.value.target_jig_ver = exp.jig_ver;
  refreshDbViews();
}

function formatMeta(meta) {
  if (!meta || typeof meta !== "object") return "-";
  const entries = Object.entries(meta);
  if (entries.length === 0) return "-";
  return entries.map(([k, v]) => `${k}=${typeof v === "object" ? JSON.stringify(v) : v}`).join(", ");
}

function connectSse() {
  if (evtSource) evtSource.close();
  evtSource = new EventSource("/api/status/stream");
  evtSource.onopen = () => { sseConnected.value = true; };
  evtSource.onerror = () => { sseConnected.value = false; };
  evtSource.addEventListener("state_snapshot", (ev) => {
    snapshot.value = JSON.parse(ev.data);
  });
  evtSource.addEventListener("alert_fail_code", (ev) => {
    const alert = JSON.parse(ev.data);
    lastAlert.value = alert;
    runDiagnose(alert.fail_code, alert.run_id);
  });
  evtSource.addEventListener("db_updated", () => {
    scheduleDbRefresh();
  });
}

const interruptedSlots = computed(() => snapshot.value?.interrupted_slots || []);
const isSlotInterrupted = (slotName) => interruptedSlots.value.some((s) => s.slot === slotName);

const showRecoveryBanner = computed(() => {
  const s = snapshot.value;
  return Boolean(
    lastAlert.value
    || s?.estop_latched
    || s?.cell_state === "ERROR"
    || s?.cell_state === "RECOVERING"
    || interruptedSlots.value.length > 0
  );
});

const opModeInfo = computed(() => {
  const s = snapshot.value;
  if (!s) return { label: "OT 미연결", cls: "warn" };
  if (s.estop_latched) return { label: "비상정지 잠금 (CLEAR_ESTOP 필요)", cls: "err" };
  if (s.cell_state === "ERROR" || s.cell_state === "RECOVERING") {
    return { label: "장애 대기 (CONFIRM_RECOVERY 필요)", cls: "err" };
  }
  if (interruptedSlots.value.length > 0) {
    const desc = interruptedSlots.value.map((x) => `${x.slot}:${x.fsm}`).join(", ");
    return { label: `트레이 복구 대기 (${desc})`, cls: "warn" };
  }
  if (!s.running) return { label: "정지 대기 (START 필요)", cls: "warn" };
  if (s.paused && s.batch_paused) return { label: "전체 일시정지 (PAUSE ALL)", cls: "warn" };
  if (s.paused) return { label: "사이클 일시정지 (PAUSE CYCLE)", cls: "warn" };
  if (s.batch_paused) return { label: "배치 일시정지 (PAUSE BATCH)", cls: "warn" };
  return { label: "자동 운전 중 (RUNNING)", cls: "ok" };
});

const canApplyOrder = computed(() => {
  const st = snapshot.value?.cell_state;
  return !st || st === "IDLE" || st === "WAIT_AVAILABLE_SLOT";
});

const canStart = computed(() => {
  const s = snapshot.value;
  if (!s) return true;
  return !s.estop_latched && s.cell_state !== "ERROR" && (!s.running || s.paused || s.batch_paused);
});

const canResume = computed(() => {
  const s = snapshot.value;
  return Boolean(s && !s.estop_latched && s.cell_state !== "ERROR" && (s.paused || s.batch_paused));
});

const canPause = computed(() => Boolean(snapshot.value?.running));
const canClearEstop = computed(() => {
  const s = snapshot.value;
  return Boolean(s && (s.estop_latched === true || (s.estop_latched === undefined && s.cell_state === "ERROR")));
});
const canConfirmRecovery = computed(() => {
  const s = snapshot.value;
  return Boolean(s && !s.estop_latched && (s.cell_state === "ERROR" || s.cell_state === "RECOVERING"));
});
const canResumeReturn = computed(() => {
  const s = snapshot.value;
  if (!s || s.estop_latched || s.cell_state === "ERROR" || !s.running || s.batch_paused) return false;
  const hasLocked = interruptedSlots.value.some((x) => x.fsm === "HANDOVER_LOCKED" || x.fsm === "RETURNING_LOCKED");
  return !hasLocked && interruptedSlots.value.some((x) => x.fsm === "ON_AMR");
});
const canResetSlot = (slotName, fsm) => {
  const s = snapshot.value;
  if (!s || s.estop_latched) return false;
  if (["HANDOVER_LOCKED", "ON_AMR", "RETURNING_LOCKED"].includes(fsm)) {
    return isSlotInterrupted(slotName);
  }
  if (fsm === "LOADING" || fsm === "FULL_WAIT") {
    return !s.running || Boolean(s.paused);
  }
  return false;
};
const confirmResetSlotGuard = (slotName, fsm) => {
  if (fsm === "ON_AMR") {
    const typed = window.prompt(
      `⚠ 오클릭 방지 가드 (12/22 task-5711 교훈)\n현재 ${slotName} 트레이가 TB3에 탑재(ON_AMR)되어 있습니다.\n정말 수동 초기화하려면 "${slotName}"을(를) 정확히 입력하세요.`
    );
    return typed !== null && typed.trim().toUpperCase() === slotName.toUpperCase();
  }
  return true;
};

const cycleStageClass = (stageIdx) => {
  const st = snapshot.value?.cell_state || "";
  if (st === "ERROR" || st === "RECOVERING") return stageIdx === 0 ? "fault" : "";
  if (st === "WAIT_AVAILABLE_SLOT") return stageIdx === 0 ? "wait" : "";
  if (stageIdx === 0 && st === "IDLE") return "active";
  if (stageIdx === 1 && st === "INSPECT") return "active";
  if (stageIdx === 2 && (st === "PICK" || st === "PLACE_OK" || st === "PLACE_NG" || st === "TRAY_FULL_EVENT")) return "active";
  return "";
};

const batchStageClass = (stageIdx) => {
  const st = snapshot.value?.amr_state || "";
  if (st.includes("ERROR") || st.includes("RECOVERING")) return "fault";
  if (stageIdx === 0 && (st === "TRAY_FULL" || st === "DOCKED")) return "active";
  if (stageIdx === 1 && (st === "TRAY_LOADED" || st === "MOVING_NEXT")) return "active";
  if (stageIdx === 2 && st === "RETURN_DOCKED") return "active";
  return "";
};

const slotEntries = computed(() => {
  const slots = snapshot.value?.slots || {
    SLOT_A: { fsm: "READY_EMPTY", count: 0, capacity: 6 },
    SLOT_B: { fsm: "READY_EMPTY", count: 0, capacity: 6 },
  };
  return Object.entries(slots);
});

const SLOT_STATE_LABELS = {
  READY_EMPTY: "빈 슬롯 (적재 대기)",
  LOADING: "SO-101 적재 중",
  FULL_WAIT: "만재 (Dobot 상차 대기)",
  HANDOVER_LOCKED: "Dobot 상차 이동 중 (잠금)",
  ON_AMR: "TB3 AMR 탑재 이송 중 (작업대 비움)",
  RETURNING_LOCKED: "Dobot 빈 트레이 복귀 중 (잠금)",
};

function slotBoxClass(fsm) {
  if (fsm === "LOADING") return "slot-loading";
  if (fsm === "FULL_WAIT") return "slot-full";
  if (fsm === "HANDOVER_LOCKED" || fsm === "RETURNING_LOCKED") return "slot-locked";
  if (fsm === "ON_AMR") return "slot-amr";
  return "";
}

function slotFillColor(fsm) {
  if (fsm === "LOADING") return "#38bdf8";
  if (fsm === "FULL_WAIT") return "#2ea043";
  if (fsm === "HANDOVER_LOCKED" || fsm === "RETURNING_LOCKED") return "#f0883e";
  if (fsm === "ON_AMR") return "#d29922";
  return "#30363d";
}

function eventRowClass(ev) {
  if (ev.fail_code !== "NONE" || ev.state.includes("ERROR") || ev.event.includes("ESTOP")) return "ev-fault";
  if (["WAIT_TRAY", "TRAY_FULL", "DOCKED", "TRAY_LOADED", "MOVING_NEXT", "RETURN_DOCKED"].includes(ev.state)) {
    return "ev-batch";
  }
  return "ev-cycle";
}

const tb3X = computed(() => {
  const st = snapshot.value?.amr_state || "WAIT_TRAY";
  if (st === "MOVING_NEXT") return 680;
  if (st === "TRAY_LOADED") return 615;
  return 545;
});

const anyOnAmrSlot = computed(() => {
  const found = slotEntries.value.find(([, info]) => info.fsm === "ON_AMR");
  return found ? found[0] : "";
});

const partTypeEntries = computed(() => Object.entries(snapshot.value?.counters?.by_part_type || {}));
const yieldPct = computed(() => {
  const ok = snapshot.value?.counters?.ok_total ?? 0;
  const ng = snapshot.value?.counters?.ng_total ?? 0;
  const tot = ok + ng;
  return tot > 0 ? ((ok / tot) * 100).toFixed(1) : "-";
});

const uniqueExpTags = computed(() => [...new Set(experiments.value.map((e) => e.exp_tag))]);

const exportUrl = computed(() => {
  const qs = new URLSearchParams();
  if (compareFilter.value.baseline_exp_tag) qs.set("exp_tag", compareFilter.value.baseline_exp_tag);
  return `/api/runs/export?${qs.toString()}`;
});

function deltaClass(val) {
  if (val === null || val === undefined || val === 0) return "";
  return val < 0 ? "good-delta" : "bad-delta";
}

function barPct(val, other) {
  if (val === null || val === undefined) return "0%";
  const maxVal = Math.max(Number(val) || 0, Number(other) || 0);
  if (maxVal <= 0) return "0%";
  return `${Math.max(4, Math.round((Number(val) / maxVal) * 100))}%`;
}

const kpiCompareRows = computed(() => {
  const b = compareResult.value?.baseline;
  const t = compareResult.value?.target;
  const d = compareResult.value?.delta_pct || {};
  if (!b) return [];
  return [
    { label: "CYCLE 평균 (ms)", bv: b.cycle_total_ms.avg, tv: t?.cycle_total_ms?.avg ?? null, delta: d.cycle_total_ms_avg_pct },
    { label: "BATCH 평균 (ms)", bv: b.batch_total_ms.avg, tv: t?.batch_total_ms?.avg ?? null, delta: d.batch_total_ms_avg_pct },
    { label: "핸드오버 대기 (wait_ms)", bv: b.handover_wait_ms.avg_all_cycles, tv: t?.handover_wait_ms?.avg_all_cycles ?? null, delta: d.handover_wait_ms_avg_pct },
    { label: "안착 오차 (place_err_mm)", bv: b.place_err_mm.avg, tv: t?.place_err_mm?.avg ?? null, delta: d.place_err_mm_avg_pct },
    { label: "도킹 위치 오차 (mm)", bv: b.dock_pos_err_mm.avg, tv: t?.dock_pos_err_mm?.avg ?? null, delta: d.dock_pos_err_mm_avg_pct },
    { label: "도킹 각도 오차 (deg)", bv: b.dock_yaw_err_deg.avg, tv: t?.dock_yaw_err_deg?.avg ?? null, delta: d.dock_yaw_err_deg_avg_pct },
  ];
});

function buildSparkline(values, refLimit = null) {
  if (!values || values.length === 0) return { points: "", circles: [], maxY: 1, refY: null };
  const w = 360;
  const h = 80;
  const pad = 10;
  const maxY = Math.max(...values, refLimit || 0, 1);
  const stepX = values.length > 1 ? (w - pad * 2) / (values.length - 1) : 0;
  const circles = values.map((v, i) => {
    const x = pad + i * stepX;
    const y = h - pad - ((v / maxY) * (h - pad * 2));
    return { x: Number(x.toFixed(1)), y: Number(y.toFixed(1)), v };
  });
  const points = circles.map((c) => `${c.x},${c.y}`).join(" ");
  const refY = refLimit !== null ? Number((h - pad - ((refLimit / maxY) * (h - pad * 2))).toFixed(1)) : null;
  return { points, circles, maxY, refY };
}

const cycleSpark = computed(() => {
  const vals = runs.value.filter((r) => r.record_type === "CYCLE" && r.total_ms !== null).slice(0, 25).reverse().map((r) => Number(r.total_ms));
  return buildSparkline(vals);
});

const dockSpark = computed(() => {
  const vals = runs.value.filter((r) => r.record_type === "BATCH" && r.dock_pos_err_mm !== null).slice(0, 25).reverse().map((r) => Number(r.dock_pos_err_mm));
  return buildSparkline(vals, 10.0);
});

function failSegments(dist) {
  if (!dist) return { okPct: 100, errPct: 0, total: 0 };
  const total = Object.values(dist).reduce((a, b) => a + b, 0);
  if (total <= 0) return { okPct: 100, errPct: 0, total: 0 };
  const ok = dist.NONE || 0;
  return {
    okPct: Math.round((ok / total) * 100),
    errPct: Math.round(((total - ok) / total) * 100),
    total,
  };
}

onMounted(async () => {
  try {
    const cur = await apiJson("/api/status/current");
    if (cur.snapshot) snapshot.value = cur.snapshot;
  } catch {
    /* ignore */
  }
  connectSse();
  await refreshHealth();
  await refreshDbViews();
  healthTimer = setInterval(refreshHealth, 5000);
});

onUnmounted(() => {
  if (evtSource) evtSource.close();
  if (healthTimer) clearInterval(healthTimer);
});
</script>

<template>
  <header class="topbar">
    <h1>Bearing Vision &amp; AMR 경량 MES</h1>
    <div class="badges">
      <span class="badge" :class="opModeInfo.cls">{{ opModeInfo.label }}</span>
      <span class="badge" :class="health.db_connected ? 'ok' : 'err'">
        PostgreSQL: {{ health.db_connected ? "연결됨" : "단절(OT 무중단)" }}
      </span>
      <span class="badge" :class="health.ot_bridge_online ? 'ok' : 'warn'">
        OT 브리지: {{ health.ot_bridge_online ? "온라인" : "오프라인" }}
        <template v-if="health.ot_last_telemetry_age_ms !== null">({{ health.ot_last_telemetry_age_ms }}ms)</template>
      </span>
      <span class="badge" :class="sseConnected ? 'ok' : 'warn'">
        SSE: {{ sseConnected ? "Push 수신" : "재연결 중" }}
      </span>
      <span class="badge" :class="health.gms_configured ? 'ok' : 'warn'">
        AI: {{ health.gms_configured ? `GMS (${health.models?.track_a || "LLM"})` : "Rule Fallback" }}
      </span>
      <label class="badge" style="cursor: pointer;">
        <input type="checkbox" v-model="ttsEnabled" /> 음성 안내(TTS)
      </label>
    </div>
  </header>

  <nav class="tabs">
    <button class="tab-btn" :class="{ active: activeTab === 'ops' }" @click="activeTab = 'ops'">
      실시간 E2E 관제 · 운전
    </button>
    <button class="tab-btn" :class="{ active: activeTab === 'analytics' }" @click="activeTab = 'analytics'">
      실험 KPI 비교 · 로그 분석 ({{ runs.length }})
    </button>
  </nav>

  <div class="container">
    <!-- Inline 3-Step Recovery & Interrupted Slot Banner -->
    <div v-if="showRecoveryBanner" class="alert-banner" style="flex-direction: column; align-items: stretch; gap: 8px;">
      <div style="display: flex; justify-content: space-between; align-items: center; flex-wrap: wrap; gap: 8px;">
        <div>
          <strong>[{{ interruptedSlots.length > 0 && !snapshot?.estop_latched && snapshot?.cell_state !== "ERROR" ? "트레이 인터록 · 복구 대기" : "장애/비상정지 경보" }}]</strong>
          {{ snapshot?.last_fail_code || lastAlert?.fail_code || "COM_TIMEOUT" }} ·
          CELL={{ snapshot?.cell_state || lastAlert?.state }} · run={{ snapshot?.run_id || lastAlert?.run_id }}
        </div>
        <div class="recovery-wizard">
          <button class="info" :disabled="busyAction || !canClearEstop" @click="sendOpCmd('CLEAR_ESTOP', 'ALL', 'inline clear')">
            1. CLEAR_ESTOP
          </button>
          <span>→</span>
          <button class="info" :disabled="busyAction || !canConfirmRecovery" @click="() => { const p = buildResolutionPayload('inline recover'); sendOpCmd('CONFIRM_RECOVERY', 'ALL', p.operator_note, true, p); }">
            2. CONFIRM_RECOVERY
          </button>
          <span>→</span>
          <button :disabled="busyAction || !canStart" @click="sendOpCmd('START', 'ALL', 'inline restart')">
            3. START 재개
          </button>
          <button v-if="lastAlert && !snapshot?.estop_latched && snapshot?.cell_state !== 'ERROR' && interruptedSlots.length === 0" class="secondary" @click="lastAlert = null">닫기</button>
        </div>
      </div>
      <div class="row" style="gap: 6px; padding-top: 6px; border-top: 1px solid rgba(255,255,255,0.12); align-items: center;">
        <select v-model="recoveryForm.action_category" style="max-width: 170px;">
          <option value="DIFFUSER_ADJUST">조명·디퓨저 보정</option>
          <option value="MARKER_RECAL">마커 재캘리브레이션</option>
          <option value="JIG_CLEAN">지그·그리퍼 정리</option>
          <option value="DOCK_ALIGN">도킹 가이드 정렬</option>
          <option value="NET_RESET">통신·노드 재확인</option>
          <option value="OTHER">기타 현장 조치</option>
        </select>
        <input v-model="recoveryForm.operator_note" placeholder="현장 조치 기록 (Living KB 자동 적재 — 예: 반사광 제거, 트레이 정리)" style="flex: 2; min-width: 200px;" />
        <label class="small" style="display: flex; align-items: center; gap: 4px; cursor: pointer;">
          <input type="checkbox" v-model="recoveryForm.sop_update_needed" /> SOP 개정 권고
        </label>
        <input v-if="recoveryForm.sop_update_needed" v-model="recoveryForm.sop_draft" placeholder="SOP 보완 초안" style="flex: 1; min-width: 150px;" />
      </div>
      <div v-if="interruptedSlots.length > 0" style="display: flex; justify-content: space-between; align-items: center; flex-wrap: wrap; gap: 8px; padding-top: 6px; border-top: 1px solid rgba(255,255,255,0.12);">
        <div class="small" style="color: #ffd8a8;">
          <strong>이중 적재 방지 인터록 활성:</strong>
          중단된 트레이(
          <span v-for="(item, idx) in interruptedSlots" :key="item.slot" class="mono">
            {{ idx > 0 ? ", " : "" }}{{ item.slot }}={{ item.fsm }}
          </span>
          ) 정리 전까지 TB3 새 배치를 출발시키지 않습니다.
        </div>
        <div class="recovery-wizard">
          <template v-for="item in interruptedSlots" :key="item.slot">
            <button
              v-if="item.fsm === 'ON_AMR'"
              class="info"
              :disabled="busyAction || !canResumeReturn"
              :title="!snapshot?.running ? '3. START 재개 후 실행 가능' : ''"
              @click="() => { const p = buildResolutionPayload(`MES UI resume return ${item.slot}`); sendOpCmd('RESUME_RETURN', item.slot, p.operator_note, `${item.slot} 트레이가 TB3 위에 안전하게 실려 있고 경로가 확보되었나요? TB3가 먼저 복귀 도킹 후 트레이를 반납합니다.`, p); }"
            >
              TB3 복귀 회수 ({{ item.slot }})
            </button>
            <span v-else class="small" style="color: #ffa198;">
              {{ item.slot }} Dobot 공중 정지 — 자동 복귀 불가
            </span>
            <button
              class="warn"
              :disabled="busyAction || !canResetSlot(item.slot, item.fsm)"
              @click="() => { if (!confirmResetSlotGuard(item.slot, item.fsm)) return; const p = buildResolutionPayload(`MES UI manual clear ${item.slot}`); sendOpCmd('RESET_SLOT', item.slot, p.operator_note, `현장에서 ${item.slot} 트레이를 직접 치우고 빈 트레이를 작업대 제자리에 두셨나요? (${item.fsm} → READY_EMPTY)`, p); }"
            >
              수동 정리 완료 → 슬롯 비우기 ({{ item.slot }})
            </button>
          </template>
        </div>
      </div>
    </div>

    <!-- TAB 1: LIVE OPERATIONS -->
    <template v-if="activeTab === 'ops'">
      <div class="stepper-wrap">
        <div class="stepper-track">
          <div class="stepper-title">
            <strong>Track A · 작업 셀 사이클 (CYCLE)</strong>
            <span class="mono">{{ snapshot?.cell_state || "OFFLINE" }}</span>
          </div>
          <div class="steps-row">
            <div class="step-pill" :class="cycleStageClass(0)">1. 공급 / 슬롯대기</div>
            <div class="step-pill" :class="cycleStageClass(1)">2. 비전 검사 (D435i)</div>
            <div class="step-pill" :class="cycleStageClass(2)">3. SO-101 6구 적재</div>
          </div>
        </div>
        <div class="stepper-track">
          <div class="stepper-title">
            <strong>Track B · 물류 배치 (BATCH)</strong>
            <span class="mono">{{ snapshot?.amr_state || "OFFLINE" }}</span>
          </div>
          <div class="steps-row">
            <div class="step-pill" :class="batchStageClass(0)">4. 상차 도킹 · LOAD</div>
            <div class="step-pill" :class="batchStageClass(1)">5. 하역 이송 · 복귀</div>
            <div class="step-pill" :class="batchStageClass(2)">6. 트레이 원위치</div>
          </div>
        </div>
      </div>

      <div class="ops-grid">
        <section>
          <div class="card">
            <h2>1. 작업 지시 발행 (Work Order)</h2>
            <div class="field">
              <label>Run ID (발행 후 자동 증가)</label>
              <input v-model="orderForm.run_id" />
            </div>
            <div class="row">
              <div class="field">
                <label>목표 품번</label>
                <select v-model="orderForm.target_part_type">
                  <option value="608ZZ">608ZZ</option>
                  <option value="607ZZ">607ZZ</option>
                  <option value="606ZZ">606ZZ</option>
                  <option value="DUMMY_608">DUMMY_608</option>
                </select>
              </div>
              <div class="field">
                <label>트레이 용량</label>
                <input type="number" min="1" max="6" v-model="orderForm.tray_capacity" />
              </div>
            </div>
            <div class="row">
              <div class="field">
                <label>실험 태그</label>
                <input v-model="orderForm.exp_tag" />
              </div>
              <div class="field">
                <label>지그 버전</label>
                <input v-model="orderForm.jig_ver" />
              </div>
            </div>
            <button :disabled="busyAction || !canApplyOrder" @click="submitWorkOrder" style="width: 100%;">
              {{ canApplyOrder ? "작업 지시 저장 + OT 적용" : "IDLE / 슬롯대기 상태에서만 변경 가능" }}
            </button>
            <div v-if="workOrders.length > 0" style="margin-top: 8px;">
              <div class="small" style="margin-bottom: 3px;">최근 작업지시 ({{ workOrders.length }})</div>
              <div v-for="wo in workOrders.slice(0, 3)" :key="wo.run_id" class="small mono">
                [{{ wo.status }}] {{ wo.run_id }} · {{ wo.target_part_type }}({{ wo.tray_capacity }}구)
              </div>
            </div>
          </div>

          <div class="card">
            <h2>2. OT 운전 명령 <span class="small">(상태별 자동 잠금)</span></h2>
            <div class="row">
              <button :disabled="busyAction || !canStart" @click="sendOpCmd('START', 'ALL', 'MES UI start')">START</button>
              <button class="secondary" :disabled="busyAction || !canResume" @click="sendOpCmd('RESUME', 'ALL', 'MES UI resume')">RESUME</button>
              <button class="warn" :disabled="busyAction || !canPause" @click="sendOpCmd('PAUSE', 'CYCLE', 'cycle pause')">PAUSE (CYCLE)</button>
              <button class="warn" :disabled="busyAction || !canPause" @click="sendOpCmd('PAUSE', 'ALL', 'all pause')">PAUSE (ALL)</button>
            </div>
            <div class="row">
              <button class="danger" :disabled="busyAction" @click="sendOpCmd('ESTOP', 'ALL', 'MES UI E-Stop', true)">ESTOP</button>
              <button class="info" :disabled="busyAction || !canClearEstop" @click="sendOpCmd('CLEAR_ESTOP', 'ALL', 'MES UI clear')">CLEAR_ESTOP</button>
              <button class="info" :disabled="busyAction || !canConfirmRecovery" @click="sendOpCmd('CONFIRM_RECOVERY', 'ALL', 'MES UI recover', true)">CONFIRM_RECOVERY</button>
            </div>
            <p class="small mono" v-if="cmdStatus">{{ cmdStatus }}</p>
          </div>

          <div class="card">
            <h2>3. AI 장애 진단 · 병목 브리핑 <span class="small">(Read-Only · 제어 0%)</span></h2>
            <div class="field" style="margin-bottom: 6px;">
              <select v-model="healthExpTag" aria-label="병목 분석 대상 exp_tag">
                <option value="">전체 실험 (ALL)</option>
                <option v-for="t in uniqueExpTags" :key="'hb-' + t" :value="t">{{ t }}</option>
              </select>
            </div>
            <div class="row" style="margin-bottom: 8px;">
              <button class="info" :disabled="busyAi" @click="runDiagnose()" style="flex: 1;">
                현재 상태 즉시 진단
              </button>
              <button class="secondary" :disabled="busyAi" @click="runHealthBrief()" style="flex: 1;">
                라인 병목·드리프트 분석
              </button>
            </div>
            <div v-if="aiDiag" style="margin-bottom: 10px;">
              <div class="row" style="margin-bottom: 4px; gap: 6px;">
                <span class="badge" :class="aiDiag.fallback ? 'warn' : 'ok'">
                  {{ aiDiag.fallback ? "Fallback" : "GMS Live" }} · {{ aiDiag.model_used }} ({{ aiDiag.latency_ms }}ms)
                </span>
                <span v-if="(aiDiag.recurring_count || 0) >= 2" class="badge err">
                  반복 재발 {{ aiDiag.recurring_count }}회 — 현장 점검 필요
                </span>
              </div>
              <div class="pre">{{ aiDiag.summary_lines.join("\n") }}</div>
              <div v-if="(aiDiag.timeline_bullets || []).length > 0" style="margin-top: 6px; padding: 6px 8px; border-radius: 6px; background: rgba(255,255,255,0.04);">
                <div class="small" style="color: var(--accent); margin-bottom: 3px;"><strong>Time Capsule (직전 인과 타임라인)</strong></div>
                <div v-for="(tb, idx) in aiDiag.timeline_bullets" :key="idx" class="small mono">- {{ tb }}</div>
              </div>
              <div v-if="aiDiag.past_case_hint" style="margin-top: 6px; padding: 6px 8px; border-radius: 6px; background: rgba(56, 189, 248, 0.10); border: 1px solid rgba(56, 189, 248, 0.25);">
                <div class="small" style="color: #7dd3fc;"><strong>Living KB (과거 유사 조치 이력)</strong></div>
                <div class="small">{{ aiDiag.past_case_hint }}</div>
              </div>
              <div class="chips" style="margin-top: 6px;" v-if="(aiDiag.config_keys || []).length > 0">
                <span class="chip mono small" v-for="k in aiDiag.config_keys" :key="k">{{ k }}</span>
              </div>
            </div>
            <div v-if="aiHealth">
              <div class="row" style="margin-bottom: 4px; gap: 6px;">
                <span class="badge" :class="aiHealth.severity === 'CRITICAL' ? 'err' : aiHealth.severity === 'CAUTION' ? 'warn' : 'ok'">
                  라인 등급: {{ aiHealth.severity }}
                </span>
                <span v-if="aiHealth.top_priority_zone" class="badge warn">
                  최우선 구역: {{ aiHealth.top_priority_zone }}
                </span>
                <span class="badge" :class="aiHealth.fallback ? 'warn' : 'ok'">
                  {{ aiHealth.fallback ? "Fallback" : "GMS Live" }} · {{ aiHealth.model_used }} ({{ aiHealth.latency_ms }}ms)
                </span>
              </div>
              <div class="pre">{{ (aiHealth.brief_lines || []).join("\n") }}</div>
              <div v-if="aiHealth.health_snapshot?.attention_scores?.zones" style="margin-top: 8px; display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 6px;">
                <div v-for="z in aiHealth.health_snapshot.attention_scores.zones" :key="z.key" style="padding: 6px 8px; border-radius: 6px; background: rgba(255,255,255,0.04); border: 1px solid rgba(255,255,255,0.08);">
                  <div style="display: flex; justify-content: space-between; align-items: center;">
                    <span class="small"><strong>{{ z.label }}</strong></span>
                    <span class="badge mono" :class="z.score >= 70 ? 'err' : z.score >= 35 ? 'warn' : 'ok'">{{ z.score }}점 ({{ z.grade }})</span>
                  </div>
                  <div class="small" style="color: var(--muted); margin-top: 2px;">{{ (z.drivers || [])[0] || "-" }}</div>
                </div>
              </div>
              <div v-if="(aiHealth.health_snapshot?.loss_pareto?.buckets || []).length > 0" style="margin-top: 6px;">
                <div class="small" style="color: var(--muted); margin-bottom: 3px;"><strong>시간 손실 Pareto</strong></div>
                <div class="chips">
                  <span class="chip mono small" v-for="b in aiHealth.health_snapshot.loss_pareto.buckets" :key="b.key">
                    {{ b.label }}: {{ b.pct }}% ({{ b.ms }}ms)
                  </span>
                </div>
              </div>
              <div v-if="(aiHealth.next_imp_proposals || []).length > 0" style="margin-top: 6px; padding: 6px 8px; border-radius: 6px; background: rgba(34, 197, 94, 0.08);">
                <div class="small" style="color: #86efac;"><strong>다음 imp* 개선 제안</strong></div>
                <div v-for="(p, idx) in aiHealth.next_imp_proposals" :key="idx" class="small">• {{ p }}</div>
              </div>
              <div class="chips" style="margin-top: 6px;" v-if="aiHealth.health_snapshot">
                <span class="chip mono small">2-Slot 대기: {{ aiHealth.health_snapshot.handover_wait?.wait_ratio_pct ?? 0 }}%</span>
                <span class="chip mono small">도킹 평균/최대: {{ aiHealth.health_snapshot.precision?.dock_pos_avg_mm ?? "-" }}/{{ aiHealth.health_snapshot.precision?.dock_pos_max_mm ?? "-" }}mm</span>
                <span class="chip mono small">복구 손실: {{ aiHealth.health_snapshot.faults?.recovery_total_ms ?? 0 }}ms</span>
              </div>
            </div>
            <div v-if="!aiDiag && !aiHealth" class="small">
              장애 시 원인·영향·복구 3줄 가이드가 자동 생성되며, 버튼으로 2-Slot 대기 병목과 도킹 오차 드리프트를 선제 점검할 수 있습니다.
            </div>
          </div>
        </section>

        <section>
          <div class="card">
            <h2>실시간 셀 공간 배치 (2-Slot · Corridor Mutex · TB3)</h2>
            <svg viewBox="0 0 760 116" class="cell-map">
              <!-- Conveyor & Vision -->
              <rect x="12" y="34" width="110" height="48" rx="6" fill="#1f2630" stroke="#30363d" />
              <text x="67" y="54" fill="#e6edf3" font-size="11" text-anchor="middle" font-weight="bold">Conveyor</text>
              <text x="67" y="70" fill="#8b949e" font-size="10" text-anchor="middle">Modbus :5020</text>
              <line x1="122" y1="58" x2="152" y2="58" stroke="#38bdf8" stroke-width="2" />

              <!-- D435i + SO-101 -->
              <rect x="152" y="24" width="118" height="68" rx="8" fill="#1f2630" :stroke="snapshot?.corridor_locked_by === 'SO101' ? '#38bdf8' : '#30363d'" stroke-width="2" />
              <text x="211" y="46" fill="#38bdf8" font-size="11" text-anchor="middle" font-weight="bold">D435i / SO-101</text>
              <text x="211" y="64" fill="#e6edf3" font-size="11" text-anchor="middle">{{ snapshot?.cell_state || "IDLE" }}</text>
              <text x="211" y="80" fill="#8b949e" font-size="9" text-anchor="middle">NG 분리 / 6구 적재</text>

              <!-- Corridor Mutex Zone -->
              <rect x="284" y="14" width="136" height="88" rx="8" fill="#131920" :stroke="snapshot?.corridor_locked_by === 'DOBOT' ? '#f0883e' : snapshot?.corridor_locked_by === 'SO101' ? '#38bdf8' : '#30363d'" stroke-dasharray="4 3" stroke-width="2" />
              <text x="352" y="28" :fill="snapshot?.corridor_locked_by === 'DOBOT' ? '#f0883e' : '#8b949e'" font-size="9" text-anchor="middle" font-weight="bold">
                Corridor: {{ snapshot?.corridor_locked_by || "FREE" }}
              </text>

              <!-- SLOT_A & SLOT_B boxes inside Corridor -->
              <rect x="296" y="36" width="112" height="26" rx="5" fill="#1f2630" :stroke="slotFillColor(slotEntries[0]?.[1]?.fsm)" stroke-width="2" />
              <text x="352" y="53" fill="#e6edf3" font-size="10" text-anchor="middle">
                SLOT_A {{ slotEntries[0]?.[1]?.count ?? 0 }}/{{ slotEntries[0]?.[1]?.capacity ?? 6 }}
              </text>
              <rect x="296" y="68" width="112" height="26" rx="5" fill="#1f2630" :stroke="slotFillColor(slotEntries[1]?.[1]?.fsm)" stroke-width="2" />
              <text x="352" y="85" fill="#e6edf3" font-size="10" text-anchor="middle">
                SLOT_B {{ slotEntries[1]?.[1]?.count ?? 0 }}/{{ slotEntries[1]?.[1]?.capacity ?? 6 }}
              </text>

              <!-- Dobot Handover -->
              <rect x="434" y="28" width="90" height="60" rx="8" fill="#1f2630" :stroke="snapshot?.corridor_locked_by === 'DOBOT' ? '#f0883e' : '#30363d'" stroke-width="2" />
              <text x="479" y="52" fill="#f0883e" font-size="11" text-anchor="middle" font-weight="bold">Dobot</text>
              <text x="479" y="68" fill="#e6edf3" font-size="10" text-anchor="middle">상차 / 원위치</text>

              <!-- TB3 Track: Dock <-> Drop-off -->
              <line x1="540" y1="92" x2="732" y2="92" stroke="#30363d" stroke-width="3" stroke-linecap="round" />
              <text x="562" y="106" fill="#8b949e" font-size="9" text-anchor="middle">도킹존</text>
              <text x="705" y="106" fill="#8b949e" font-size="9" text-anchor="middle">하역장(1.5m)</text>
              <g :transform="`translate(${tb3X}, 34)`">
                <rect x="0" y="0" width="66" height="44" rx="7" fill="#1f2630" :stroke="anyOnAmrSlot ? '#d29922' : '#2ea043'" stroke-width="2" />
                <text x="33" y="18" fill="#e6edf3" font-size="10" text-anchor="middle" font-weight="bold">TB3 AMR</text>
                <text x="33" y="34" :fill="anyOnAmrSlot ? '#f0c954' : '#8b949e'" font-size="9" text-anchor="middle">
                  {{ anyOnAmrSlot || (snapshot?.amr_state || "WAIT") }}
                </text>
              </g>
            </svg>

            <div class="kpi-grid">
              <div class="kpi">
                <div class="label">활성 Run / 태그</div>
                <div class="val" style="font-size: 13px;">{{ snapshot?.run_id || "-" }} ({{ snapshot?.exp_tag || "-" }})</div>
              </div>
              <div class="kpi">
                <div class="label">OK / NG (양품률)</div>
                <div class="val">{{ snapshot?.counters?.ok_total ?? 0 }} / {{ snapshot?.counters?.ng_total ?? 0 }} ({{ yieldPct }}%)</div>
              </div>
              <div class="kpi">
                <div class="label">배치 완주 (batches_done)</div>
                <div class="val">{{ snapshot?.counters?.batches_done ?? 0 }}</div>
              </div>
              <div class="kpi">
                <div class="label">최근 도킹 오차</div>
                <div class="val" style="font-size: 13px;">
                  <template v-if="snapshot?.amr_dock?.dock_pos_err_mm !== null && snapshot?.amr_dock?.dock_pos_err_mm !== undefined">
                    {{ Number(snapshot.amr_dock.dock_pos_err_mm).toFixed(2) }}mm / {{ Number(snapshot.amr_dock.dock_yaw_err_deg).toFixed(2) }}°
                  </template>
                  <template v-else>-</template>
                </div>
              </div>
            </div>

            <div class="chips" v-if="partTypeEntries.length > 0">
              <span class="chip mono" v-for="[ptype, cnt] in partTypeEntries" :key="ptype">
                {{ ptype }}: <strong>{{ cnt }}</strong>
              </span>
            </div>

            <div class="row">
              <div v-for="[name, info] in slotEntries" :key="name" class="slot-box" :class="slotBoxClass(info.fsm)">
                <div class="slot-header">
                  <span>{{ name }}</span>
                  <span class="mono">{{ info.count }} / {{ info.capacity }}</span>
                </div>
                <div class="slot-state-tag mono">{{ info.fsm }} · {{ SLOT_STATE_LABELS[info.fsm] || info.fsm }}</div>
                <div class="pockets">
                  <div
                    v-for="idx in info.capacity"
                    :key="idx"
                    class="pocket"
                    :class="{
                      filled: idx <= info.count,
                      'next-pocket': info.fsm === 'LOADING' && idx === info.count + 1
                    }"
                  >
                    {{ idx }}
                  </div>
                </div>
                <div v-if="canResetSlot(name, info.fsm) || (isSlotInterrupted(name) && info.fsm === 'ON_AMR')" class="row" style="margin-top: 8px; margin-bottom: 0;">
                  <button
                    v-if="isSlotInterrupted(name) && info.fsm === 'ON_AMR'"
                    class="info mini-btn"
                    :disabled="busyAction || !canResumeReturn"
                    @click="sendOpCmd('RESUME_RETURN', name, `slot card resume ${name}`, `${name} 트레이가 TB3 위에 안전하게 실려 있나요? TB3 복귀 회수를 시작합니다.`)"
                  >
                    TB3 복귀 회수
                  </button>
                  <button
                    v-if="canResetSlot(name, info.fsm)"
                    class="warn mini-btn"
                    :disabled="busyAction"
                    @click="() => { if (!confirmResetSlotGuard(name, info.fsm)) return; sendOpCmd('RESET_SLOT', name, `slot card reset ${name}`, `현장에서 ${name} 트레이를 정리하고 빈 상태로 초기화할까요? (${info.fsm} → READY_EMPTY)`); }"
                  >
                    수동 정리 → 비우기
                  </button>
                </div>
              </div>
            </div>
          </div>

          <div class="card">
            <div class="row" style="justify-content: space-between;">
              <h2 style="margin: 0;">실시간 이벤트 타임라인 (고정 스크롤 · 색상 구분)</h2>
              <div class="row" style="margin: 0;">
                <label class="small" style="cursor: pointer;">
                  <input type="checkbox" v-model="eventFailOnly" @change="refreshDbViews" /> 오류만 보기
                </label>
                <span v-if="selectedRunFilter" class="badge warn">
                  run={{ selectedRunFilter }}
                  <button class="link-btn" @click="selectRunFilter(selectedRunFilter)" style="margin-left: 4px;">해제</button>
                </span>
                <button class="secondary mini-btn" @click="refreshDbViews">새로고침</button>
              </div>
            </div>
            <div class="table-scroll">
              <table>
                <thead>
                  <tr>
                    <th>시각</th>
                    <th>Run ID</th>
                    <th>상태</th>
                    <th>이벤트</th>
                    <th>step(ms)</th>
                    <th>fail_code</th>
                    <th>상세 수치 (meta JSONB)</th>
                  </tr>
                </thead>
                <tbody>
                  <tr v-for="(ev, idx) in events" :key="idx" :class="eventRowClass(ev)">
                    <td class="mono">{{ (ev.recorded_at || "").slice(11, 19) }}</td>
                    <td><button class="link-btn mono" @click="selectRunFilter(ev.run_id)">{{ ev.run_id }}</button></td>
                    <td class="mono">{{ ev.state }}</td>
                    <td class="mono">{{ ev.event }}</td>
                    <td class="mono">{{ ev.step_ms }}</td>
                    <td :style="{ color: ev.fail_code === 'NONE' ? 'var(--muted)' : '#ffa198' }">{{ ev.fail_code }}</td>
                    <td class="mono small">{{ formatMeta(ev.meta) }}</td>
                  </tr>
                </tbody>
              </table>
            </div>
          </div>
        </section>
      </div>
    </template>

    <!-- TAB 2: ANALYTICS & LOGS -->
    <template v-else>
      <div class="card" v-if="experiments.length > 0">
        <h2>DB 보유 실험 코호트 요약 ({{ experiments.length }}종)</h2>
        <div class="table-scroll" style="max-height: 200px;">
          <table>
            <thead>
              <tr>
                <th>exp_tag</th>
                <th>jig_ver</th>
                <th>mode</th>
                <th>CYCLE 수</th>
                <th>BATCH 수</th>
                <th>최근 기록</th>
                <th>비교 지정</th>
              </tr>
            </thead>
            <tbody>
              <tr v-for="(exp, idx) in experiments" :key="idx">
                <td class="mono">{{ exp.exp_tag }}</td>
                <td class="mono">{{ exp.jig_ver }}</td>
                <td class="mono">{{ exp.mode }}</td>
                <td class="mono">{{ exp.cycle_n }}</td>
                <td class="mono">{{ exp.batch_n }}</td>
                <td class="mono small">{{ (exp.last_recorded_at || "").slice(0, 19) }}</td>
                <td>
                  <div class="row" style="margin: 0;">
                    <button class="info mini-btn" @click="setBaselineExp(exp)">Baseline</button>
                    <button class="secondary mini-btn" @click="setTargetExp(exp)">Target</button>
                  </div>
                </td>
              </tr>
            </tbody>
          </table>
        </div>
      </div>

      <div class="analytics-grid">
        <div class="card">
          <h2>최근 CYCLE 소요시간 추세 (ms)</h2>
          <svg viewBox="0 0 360 80" class="spark-svg" v-if="cycleSpark.circles.length > 0">
            <polyline fill="none" stroke="#38bdf8" stroke-width="2" :points="cycleSpark.points" />
            <circle v-for="(c, idx) in cycleSpark.circles" :key="idx" :cx="c.x" :cy="c.y" r="3" fill="#38bdf8">
              <title>{{ c.v }} ms</title>
            </circle>
          </svg>
          <div v-else class="small">CYCLE 데이터 대기 중</div>
        </div>

        <div class="card">
          <h2>최근 BATCH 도킹 위치 오차 추세 (mm · 점선=허용한계 10mm)</h2>
          <svg viewBox="0 0 360 80" class="spark-svg" v-if="dockSpark.circles.length > 0">
            <line v-if="dockSpark.refY !== null" x1="10" :y1="dockSpark.refY" x2="350" :y2="dockSpark.refY" stroke="#f85149" stroke-dasharray="4 3" stroke-width="1.5" />
            <polyline fill="none" stroke="#3fb950" stroke-width="2" :points="dockSpark.points" />
            <circle v-for="(c, idx) in dockSpark.circles" :key="idx" :cx="c.x" :cy="c.y" r="3.5" :fill="c.v > 10 ? '#f85149' : '#3fb950'">
              <title>{{ c.v }} mm</title>
            </circle>
          </svg>
          <div v-else class="small">BATCH 도킹 데이터 대기 중</div>
        </div>
      </div>

      <div class="card">
        <div class="row" style="justify-content: space-between;">
          <h2 style="margin: 0;">실험 전후 KPI 비교 (/api/analytics/compare)</h2>
          <div class="row" style="margin: 0;">
            <label class="small" style="cursor: pointer;">
              <input type="checkbox" v-model="includeDev" @change="refreshDbViews" /> dev_test 포함
            </label>
            <a :href="exportUrl" style="color: var(--accent); font-size: 13px; font-weight: 600;">runs.csv 다운로드</a>
          </div>
        </div>
        <div class="row" style="margin-top: 10px;">
          <div class="field">
            <label>Baseline exp_tag</label>
            <select v-model="compareFilter.baseline_exp_tag" @change="refreshDbViews">
              <option v-for="tag in uniqueExpTags" :key="tag" :value="tag">{{ tag }}</option>
              <option v-if="uniqueExpTags.length === 0" value="dev_test">dev_test</option>
            </select>
          </div>
          <div class="field">
            <label>Target exp_tag (비교 대상)</label>
            <select v-model="compareFilter.target_exp_tag" @change="refreshDbViews">
              <option value="">(선택 안 함)</option>
              <option v-for="tag in uniqueExpTags" :key="tag" :value="tag">{{ tag }}</option>
            </select>
          </div>
          <div class="field">
            <label>Baseline jig_ver (선택)</label>
            <input v-model="compareFilter.baseline_jig_ver" placeholder="전체" />
          </div>
          <div class="field">
            <label>Target jig_ver (선택)</label>
            <input v-model="compareFilter.target_jig_ver" placeholder="전체" />
          </div>
          <button class="info" @click="refreshDbViews" style="margin-top: 14px;">비교 조회</button>
        </div>

        <table v-if="compareResult">
          <thead>
            <tr>
              <th>핵심 정량 지표</th>
              <th>Baseline ({{ compareResult.baseline.exp_tag }})</th>
              <th>Target ({{ compareResult.target?.exp_tag || "-" }})</th>
              <th>시각 비교 (상/하)</th>
              <th>변화율 (%)</th>
            </tr>
          </thead>
          <tbody>
            <tr v-for="row in kpiCompareRows" :key="row.label">
              <td>{{ row.label }}</td>
              <td class="mono">{{ row.bv ?? "-" }}</td>
              <td class="mono">{{ row.tv ?? "-" }}</td>
              <td>
                <div class="bar-wrap">
                  <div class="bar-track"><div class="bar-fill bar-base" :style="{ width: barPct(row.bv, row.tv) }"></div></div>
                  <div v-if="row.tv !== null" class="bar-track"><div class="bar-fill bar-target" :style="{ width: barPct(row.tv, row.bv) }"></div></div>
                </div>
              </td>
              <td class="mono" :class="deltaClass(row.delta)">{{ row.delta ?? "-" }}</td>
            </tr>
          </tbody>
        </table>

        <div v-if="compareResult" class="analytics-grid" style="margin-top: 10px;">
          <div>
            <div class="small">
              Baseline 정상/오류 비율 (NONE {{ failSegments(compareResult.baseline.fail_code_dist).okPct }}% · OK={{ compareResult.baseline.counts.ok_n }} / NG={{ compareResult.baseline.counts.ng_n }})
            </div>
            <div class="stacked-bar">
              <div class="seg-none" :style="{ width: failSegments(compareResult.baseline.fail_code_dist).okPct + '%' }"></div>
              <div class="seg-err" :style="{ width: failSegments(compareResult.baseline.fail_code_dist).errPct + '%' }"></div>
            </div>
            <div class="small mono">{{ JSON.stringify(compareResult.baseline.fail_code_dist) }}</div>
          </div>
          <div v-if="compareResult.target">
            <div class="small">
              Target 정상/오류 비율 (NONE {{ failSegments(compareResult.target.fail_code_dist).okPct }}% · OK={{ compareResult.target.counts.ok_n }} / NG={{ compareResult.target.counts.ng_n }})
            </div>
            <div class="stacked-bar">
              <div class="seg-none" :style="{ width: failSegments(compareResult.target.fail_code_dist).okPct + '%' }"></div>
              <div class="seg-err" :style="{ width: failSegments(compareResult.target.fail_code_dist).errPct + '%' }"></div>
            </div>
            <div class="small mono">{{ JSON.stringify(compareResult.target.fail_code_dist) }}</div>
          </div>
        </div>
      </div>

      <div class="analytics-grid">
        <div class="card">
          <h2>MES 자연어 로그 질의 (API-14 · Tool 근거 검증)</h2>
          <div class="chips" style="margin-bottom: 8px;">
            <button
              v-for="p in QUERY_PRESETS"
              :key="p.label"
              class="secondary mini-btn"
              :disabled="busyAi"
              @click="runAgentQuery(p.q)"
            >
              {{ p.label }}
            </button>
          </div>
          <div class="field">
            <textarea rows="2" v-model="aiQuestion"></textarea>
          </div>
          <button class="info" :disabled="busyAi" @click="runAgentQuery()" style="width: 100%; margin-bottom: 8px;">
            {{ busyAi ? "조회/분석 중..." : "질의 실행" }}
          </button>
          <template v-if="aiQueryRes">
            <div class="row" style="margin-bottom: 6px; gap: 6px;">
              <span class="badge" :class="aiQueryRes.fallback ? 'warn' : 'ok'">
                {{ aiQueryRes.fallback ? "Rule Fallback" : "GMS Live" }} · {{ aiQueryRes.model_used }} ({{ aiQueryRes.latency_ms }}ms)
              </span>
              <span class="badge" v-for="t in (aiQueryRes.tools_used || [])" :key="t">{{ t }}</span>
            </div>
            <div class="md-view" v-html="renderMarkdown(aiQueryRes.answer)"></div>
            <details style="margin-top: 6px;">
              <summary class="small" style="cursor: pointer; color: var(--accent);">조회된 Read-Only DB 원천 수치 근거 보기</summary>
              <pre class="pre" style="margin-top: 6px; max-height: 180px; overflow: auto;">{{ JSON.stringify(aiQueryRes.supporting_data, null, 2) }}</pre>
            </details>
          </template>
        </div>

        <div class="card">
          <h2>배치 · 실험 요약 리포트 스튜디오 (API-15)</h2>
          <div class="row" style="margin-bottom: 8px;">
            <button class="secondary" :disabled="busyAi" @click="runAgentReport" style="flex: 1;">
              현재 비교 조건으로 리포트 생성
            </button>
            <button v-if="aiReportRes" class="info mini-btn" @click="copyReportMarkdown">마크다운 복사</button>
            <button v-if="aiReportRes" class="secondary mini-btn" @click="downloadReportMarkdown">.md 저장</button>
          </div>
          <template v-if="aiReportRes">
            <div class="row" style="margin-bottom: 6px; gap: 6px;">
              <span class="badge" :class="aiReportRes.fallback ? 'warn' : 'ok'">
                {{ aiReportRes.fallback ? "Rule Fallback" : "GMS Live" }} · {{ aiReportRes.model_used }} ({{ aiReportRes.latency_ms }}ms)
              </span>
              <span v-if="copyNotice" class="small" style="color: var(--accent);">{{ copyNotice }}</span>
            </div>
            <div class="md-view" style="max-height: 440px; overflow: auto;" v-html="renderMarkdown(aiReportRes.markdown)"></div>
          </template>
        </div>
      </div>

      <div class="card">
        <div class="row" style="justify-content: space-between;">
          <h2 style="margin: 0;">적재 완료 runs 이력 (PostgreSQL SSOT 동기화)</h2>
          <div class="row" style="margin: 0;">
            <span v-if="selectedRunFilter" class="badge warn">
              run={{ selectedRunFilter }}
              <button class="link-btn" @click="selectRunFilter(selectedRunFilter)" style="margin-left: 4px;">해제</button>
            </span>
            <select v-model="runsSortBy" @change="refreshDbViews">
              <option value="recorded_at_desc">정렬: 최신순</option>
              <option value="dock_pos_err_desc">정렬: 도킹 오차 큰 순</option>
              <option value="place_err_desc">정렬: 안착 오차 큰 순</option>
              <option value="total_ms_desc">정렬: 소요시간 긴 순</option>
            </select>
          </div>
        </div>
        <div class="table-scroll tall">
          <table>
            <thead>
              <tr>
                <th>시각</th>
                <th>Run ID (클릭=드릴다운)</th>
                <th>태그/지그</th>
                <th>유형</th>
                <th>품번/판정</th>
                <th>total_ms</th>
                <th>wait_ms</th>
                <th>place_mm</th>
                <th>dock_mm / deg</th>
                <th>fail_code</th>
              </tr>
            </thead>
            <tbody>
              <tr v-for="(r, idx) in runs" :key="idx">
                <td class="mono">{{ (r.recorded_at || "").slice(11, 19) }}</td>
                <td><button class="link-btn mono" @click="selectRunFilter(r.run_id)">{{ r.run_id }}</button></td>
                <td class="mono">{{ r.exp_tag }} / {{ r.jig_ver }}</td>
                <td>{{ r.record_type }}</td>
                <td>{{ r.part_type }} / {{ r.verdict }}</td>
                <td class="mono">{{ r.total_ms }}</td>
                <td class="mono">{{ r.handover_wait_ms ?? "-" }}</td>
                <td class="mono">{{ r.place_err_mm ?? "-" }}</td>
                <td class="mono">{{ r.dock_pos_err_mm !== null ? `${r.dock_pos_err_mm} / ${r.dock_yaw_err_deg}` : "-" }}</td>
                <td :style="{ color: r.fail_code === 'NONE' ? 'var(--muted)' : '#ffa198' }">{{ r.fail_code }}</td>
              </tr>
            </tbody>
          </table>
        </div>
      </div>
    </template>
  </div>
</template>
