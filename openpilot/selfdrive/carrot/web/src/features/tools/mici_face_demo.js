export const FACE_DEMO_ENDPOINT = "/api/mici_face_demo";

export const FACE_DEMO_CATEGORIES = Object.freeze([
  Object.freeze({
    id: "arrival",
    title: "도착 인사",
    items: Object.freeze([
      Object.freeze({ action: "arrive_calm", label: "얌전함", durationMs: 5000 }),
      Object.freeze({ action: "arrive_normal", label: "보통", durationMs: 5000 }),
      Object.freeze({ action: "arrive_live", label: "신남", durationMs: 5000 }),
      Object.freeze({ action: "arrive_rough", label: "거침", durationMs: 5000 }),
    ]),
  }),
  Object.freeze({
    id: "greeting",
    title: "첫인사",
    items: Object.freeze([
      Object.freeze({ action: "greet_morning", label: "아침", durationMs: 3200 }),
      Object.freeze({ action: "greet_day", label: "낮", durationMs: 2600 }),
      Object.freeze({ action: "greet_evening", label: "저녁", durationMs: 3200 }),
      Object.freeze({ action: "greet_night", label: "밤", durationMs: 3700 }),
    ]),
  }),
  Object.freeze({
    id: "tap",
    title: "한 번 터치",
    items: Object.freeze([
      Object.freeze({ action: "tap_wink", label: "윙크", durationMs: 1800 }),
      Object.freeze({ action: "tap_smile", label: "미소", durationMs: 2100 }),
      Object.freeze({ action: "tap_surprise", label: "놀람", durationMs: 1800 }),
      Object.freeze({ action: "tap_tilt", label: "갸우뚱", durationMs: 2200 }),
      Object.freeze({ action: "tap_blink2", label: "깜빡×2", durationMs: 1700 }),
      Object.freeze({ action: "tap_shy", label: "수줍음", durationMs: 2200 }),
    ]),
  }),
  Object.freeze({
    id: "touch",
    title: "쓰다듬기 · 간지럼",
    items: Object.freeze([
      Object.freeze({ action: "pet_hold", label: "쓰다듬기 (3초)", durationMs: 3600 }),
      Object.freeze({ action: "tickle", label: "간지럼", durationMs: 2700 }),
    ]),
  }),
  Object.freeze({
    id: "drive_break",
    title: "장시간 주행 문구",
    items: Object.freeze([
      Object.freeze({ action: "drive_30m", label: "30분 주행 중", durationMs: 4500 }),
      Object.freeze({ action: "drive_90m", label: "1시간 30분 주행 중", durationMs: 3000 }),
      Object.freeze({ action: "drive_yawn", label: "하품", durationMs: 4500 }),
      Object.freeze({ action: "drive_cheer", label: "파이팅", durationMs: 3000 }),
    ]),
  }),
  Object.freeze({
    id: "pdw",
    title: "주차 초음파",
    items: Object.freeze([
      Object.freeze({ action: "pdw_1", label: "뒤 1단계", durationMs: 3700 }),
      Object.freeze({ action: "pdw_2", label: "뒤 2단계", durationMs: 3700 }),
      Object.freeze({ action: "pdw_3", label: "뒤 3단계 (R+비상등)", durationMs: 3700 }),
      Object.freeze({ action: "pdw_relief", label: "가까워졌다 멀어짐", durationMs: 4200 }),
      Object.freeze({ action: "pdw_around", label: "방향별 한 바퀴", durationMs: 8200 }),
      Object.freeze({ action: "pdw_boxed", label: "양쪽 · 사방 동시", durationMs: 6200 }),
      Object.freeze({ action: "pdw_park", label: "후진 접근 → 주차 P", durationMs: 6600 }),
    ]),
  }),
  Object.freeze({
    id: "gaze",
    title: "시선 마주침",
    items: Object.freeze([
      Object.freeze({ action: "eye_driver", label: "운전자", durationMs: 2300 }),
      Object.freeze({ action: "eye_passenger", label: "동승자", durationMs: 2300 }),
      Object.freeze({ action: "eye_both_alt", label: "양쪽 번갈아", durationMs: 3400 }),
      Object.freeze({ action: "eye_both_shy", label: "양쪽 수줍음", durationMs: 3200 }),
      Object.freeze({ action: "eye_both_blink2", label: "양쪽 깜빡×2", durationMs: 2100 }),
    ]),
  }),
  Object.freeze({
    id: "env",
    title: "터널 · 주차 후 기상",
    items: Object.freeze([
      Object.freeze({ action: "tunnel_day_in", label: "주간 터널 진입", durationMs: 5700 }),
      Object.freeze({ action: "tunnel_day_out", label: "주간 터널 진출", durationMs: 5700 }),
      Object.freeze({ action: "tunnel_night_in", label: "야간 터널 진입", durationMs: 5700 }),
      Object.freeze({ action: "tunnel_night_out", label: "야간 터널 진출", durationMs: 4800 }),
      Object.freeze({ action: "park_sleep_wake", label: "수면 후 도리도리 기상", durationMs: 4800 }),
    ]),
  }),
  Object.freeze({
    id: "speed",
    title: "속도 조절 · 표지판",
    items: Object.freeze([
      Object.freeze({ action: "cam_slow", label: "과속카메라 감속", durationMs: 5200 }),
      Object.freeze({ action: "bump_slow", label: "방지턱 감속", durationMs: 5200 }),
      Object.freeze({ action: "bump_jolt", label: "방지턱 통과 흔들림", durationMs: 2400 }),
      Object.freeze({ action: "school_slow", label: "어린이보호구역 감속", durationMs: 5200 }),
      Object.freeze({ action: "curve_slow", label: "커브 감속", durationMs: 5200 }),
      Object.freeze({ action: "limit_change", label: "제한속도 60→80→50", durationMs: 5600 }),
      Object.freeze({ action: "setspeed_return", label: "설정 속도 복귀", durationMs: 5200 }),
      Object.freeze({ action: "speed_up", label: "속도 올림", durationMs: 4400 }),
      Object.freeze({ action: "speed_down", label: "속도 내림", durationMs: 4400 }),
    ]),
  }),
  Object.freeze({
    id: "driving",
    title: "주행 · 주변 경고",
    items: Object.freeze([
      Object.freeze({ action: "engage", label: "주행 활성화", durationMs: 3100 }),
      Object.freeze({ action: "disengage", label: "주행 비활성화", durationMs: 3700 }),
      Object.freeze({ action: "drive_calm", label: "평온 주행", durationMs: 5200 }),
      Object.freeze({ action: "soft_smile", label: "눈 뜬 미소", durationMs: 7200 }),
      Object.freeze({ action: "bored_sour", label: "지루함 · 시큰둥", durationMs: 7200 }),
      Object.freeze({ action: "bored_nod", label: "지루함 · 꾸벅", durationMs: 7200 }),
      Object.freeze({ action: "bored_blank", label: "지루함 · 멍", durationMs: 7200 }),
      Object.freeze({ action: "fed_up", label: "답답함", durationMs: 5200 }),
      Object.freeze({ action: "lane_left", label: "차선 변경 ←", durationMs: 5200 }),
      Object.freeze({ action: "lane_right", label: "차선 변경 →", durationMs: 5200 }),
      Object.freeze({ action: "pass_look", label: "추월 시선", durationMs: 5000 }),
      Object.freeze({ action: "bsd_left", label: "측후방 좌", durationMs: 5200 }),
      Object.freeze({ action: "bsd_right", label: "측후방 우", durationMs: 5200 }),
      Object.freeze({ action: "bsd_long", label: "측후방 오래", durationMs: 22200 }),
      Object.freeze({ action: "lead_close", label: "앞차 근접 · 급제동", durationMs: 5200 }),
      Object.freeze({ action: "hands_warn", label: "핸들 잡기 경고", durationMs: 5200 }),
      Object.freeze({ action: "eyes_warn", label: "전방 주시 경고", durationMs: 5200 }),
      Object.freeze({ action: "reverse_r", label: "후진 R + 비상등", durationMs: 5200 }),
    ]),
  }),
  Object.freeze({
    id: "stopping",
    title: "정차 · 출발",
    items: Object.freeze([
      Object.freeze({ action: "drive_stop", label: "정차", durationMs: 5200 }),
      Object.freeze({ action: "stop_engage", label: "정차 중 활성화", durationMs: 5200 }),
      Object.freeze({ action: "stop_doze", label: "정차 중 졸음", durationMs: 16200 }),
      Object.freeze({ action: "touch_wake", label: "졸음 깨우기", durationMs: 5200 }),
      Object.freeze({ action: "doze_go", label: "조는 중 출발", durationMs: 5200 }),
      Object.freeze({ action: "go", label: "일반 출발", durationMs: 5200 }),
      Object.freeze({ action: "traffic_light", label: "신호 대기 · 녹색불", durationMs: 5200 }),
      Object.freeze({ action: "hold", label: "정지 유지", durationMs: 5200 }),
      Object.freeze({ action: "hold_refuse", label: "오토홀드 중 활성화 거부", durationMs: 2100 }),
      Object.freeze({ action: "resume", label: "재출발 요청", durationMs: 5200 }),
    ]),
  }),
  Object.freeze({
    id: "monitor",
    title: "운전자 감시",
    items: Object.freeze([
      Object.freeze({ action: "dm_gauge_drop", label: "DM 게이지 하강 · 회복", durationMs: 6000 }),
      Object.freeze({ action: "dm_search", label: "운전자 찾기", durationMs: 5200 }),
      Object.freeze({ action: "dm_found", label: "운전자 확인", durationMs: 2000 }),
      Object.freeze({ action: "dm_look", label: "시선 따라가기", durationMs: 5200 }),
      Object.freeze({ action: "dm_lost", label: "운전자 안 보임", durationMs: 5200 }),
      Object.freeze({ action: "phone", label: "휴대폰 사용 경고", durationMs: 5200 }),
      Object.freeze({ action: "unresp", label: "운전자 무응답", durationMs: 5200 }),
      Object.freeze({ action: "lockout", label: "활성화 잠김", durationMs: 5200 }),
    ]),
  }),
  Object.freeze({
    id: "safety",
    title: "긴급 · 안전 경고",
    items: Object.freeze([
      Object.freeze({ action: "takeover", label: "즉시 운전 전환", durationMs: 5200 }),
      Object.freeze({ action: "fault", label: "시스템 오류", durationMs: 5200 }),
      Object.freeze({ action: "aeb", label: "자동 긴급 제동", durationMs: 4600 }),
      Object.freeze({ action: "fcw", label: "전방 충돌 경고", durationMs: 4200 }),
      Object.freeze({ action: "impact", label: "충격 감지", durationMs: 3800 }),
      Object.freeze({ action: "steer_sat", label: "조향 한계", durationMs: 5200 }),
      Object.freeze({ action: "ldw", label: "차선 이탈", durationMs: 2200 }),
      Object.freeze({ action: "calib_fail", label: "보정 실패", durationMs: 5200 }),
      Object.freeze({ action: "device", label: "기기 과열", durationMs: 5200 }),
    ]),
  }),
  Object.freeze({
    id: "traffic",
    title: "앞차 · 차로 · 회전",
    items: Object.freeze([
      Object.freeze({ action: "lead", label: "앞차 따라가기", durationMs: 5200 }),
      Object.freeze({ action: "stat_lead", label: "정지 차량 감지", durationMs: 5200 }),
      Object.freeze({ action: "cutin", label: "끼어들기", durationMs: 2200 }),
      Object.freeze({ action: "lane_blocked", label: "차로 변경 불가", durationMs: 2600 }),
      Object.freeze({ action: "blink_only", label: "방향지시등", durationMs: 5200 }),
      Object.freeze({ action: "blink_turn", label: "방향지시등 켜고 회전", durationMs: 5200 }),
      Object.freeze({ action: "atc", label: "교차로 좌회전 감속", durationMs: 5200 }),
    ]),
  }),
  Object.freeze({
    id: "control",
    title: "가감속 · 운전자 조작",
    items: Object.freeze([
      Object.freeze({ action: "hard_accel", label: "급가속", durationMs: 5200 }),
      Object.freeze({ action: "hard_brake", label: "급제동", durationMs: 5200 }),
      Object.freeze({ action: "gas_override", label: "가속 페달 개입", durationMs: 5200 }),
      Object.freeze({ action: "steer_override", label: "직접 조향", durationMs: 5200 }),
      Object.freeze({ action: "personality", label: "주행 성향 변경", durationMs: 2200 }),
      Object.freeze({ action: "bookmark", label: "북마크 저장", durationMs: 2200 }),
      Object.freeze({ action: "no_engage", label: "활성화 거부", durationMs: 2600 }),
    ]),
  }),
  Object.freeze({
    id: "parking",
    title: "기어 · 비상등",
    items: Object.freeze([
      Object.freeze({ action: "gear_p", label: "주차 P", durationMs: 3200 }),
      Object.freeze({ action: "gear_d", label: "주행 D", durationMs: 2600 }),
      Object.freeze({ action: "hazard", label: "비상등", durationMs: 5200 }),
      Object.freeze({ action: "p_egpu", label: "주차 중 eGPU 준비", durationMs: 5200 }),
    ]),
  }),
  Object.freeze({
    id: "system",
    title: "기기 상태 · 보정",
    items: Object.freeze([
      Object.freeze({ action: "boot", label: "첫 시동", durationMs: 8000 }),
      Object.freeze({ action: "sleep", label: "절전", durationMs: 5200 }),
      Object.freeze({ action: "wake", label: "절전 해제", durationMs: 3600 }),
      Object.freeze({ action: "update", label: "업데이트 중", durationMs: 5200 }),
      Object.freeze({ action: "reboot_req", label: "재부팅 필요", durationMs: 5200 }),
      Object.freeze({ action: "calib", label: "카메라 보정", durationMs: 5200 }),
      Object.freeze({ action: "recalib", label: "카메라 재보정", durationMs: 5200 }),
    ]),
  }),
  Object.freeze({
    id: "hud",
    title: "시스템 표시",
    items: Object.freeze([
      Object.freeze({ action: "wifi_on", label: "와이파이 연결", durationMs: 5200 }),
      Object.freeze({ action: "wifi_search", label: "와이파이 미연결", durationMs: 5200 }),
      Object.freeze({ action: "egpu_loading", label: "eGPU 로딩", durationMs: 5200 }),
      Object.freeze({ action: "egpu_fail", label: "eGPU 로딩 실패", durationMs: 6000 }),
      Object.freeze({ action: "egpu_on", label: "eGPU 활성화", durationMs: 5000 }),
      Object.freeze({ action: "egpu_off", label: "eGPU 비활성", durationMs: 5200 }),
    ]),
  }),
]);

export const FACE_DEMO_ACTIONS = Object.freeze(
  FACE_DEMO_CATEGORIES.flatMap((category) => category.items.map((item) => item.action))
);

const ACTION_META = new Map(
  FACE_DEMO_CATEGORIES.flatMap((category) =>
    category.items.map((item) => [item.action, item])
  )
);

function notifyToast(message, tone = "info", duration = 1800) {
  if (typeof globalThis.showAppToast === "function") {
    globalThis.showAppToast(message, { tone, duration });
  }
}

export function isToolsPageActive(doc = globalThis.document) {
  const pageTools = doc?.getElementById?.("pageTools");
  if (pageTools) {
    return !pageTools.hidden && pageTools.style?.display !== "none";
  }
  try {
    // eslint-disable-next-line no-undef
    if (typeof CURRENT_PAGE !== "undefined") return CURRENT_PAGE === "tools";
  } catch {
    // ignore
  }
  return false;
}

export async function sendFaceDemoAction(action, { fetchImpl = globalThis.fetch } = {}) {
  if (typeof fetchImpl !== "function") {
    throw new Error("fetch unavailable");
  }
  const response = await fetchImpl(FACE_DEMO_ENDPOINT, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ action }),
    cache: "no-store",
  });
  let data = null;
  try {
    data = await response.json();
  } catch {
    data = null;
  }
  if (response.status === 409 || data?.error === "onroad") {
    return { ok: false, onroad: true, status: response.status, error: "onroad" };
  }
  if (!response.ok || !data?.ok) {
    return {
      ok: false,
      onroad: false,
      status: response.status,
      error: data?.error || `HTTP ${response.status}`,
    };
  }
  return { ok: true, onroad: false, status: response.status, data };
}

function escapeHtml(text) {
  return String(text)
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;");
}

function renderCardMarkup() {
  const groupsHtml = FACE_DEMO_CATEGORIES.map(
    (category) => `
      <div class="mici-face-demo__group" data-demo-group="${escapeHtml(category.id)}">
        <div class="mici-face-demo__groupTitle">${escapeHtml(category.title)}</div>
        <div class="mici-face-demo__chips" role="group" aria-label="${escapeHtml(category.title)}">
          ${category.items
            .map(
              (item) =>
                `<button type="button" class="mici-face-demo__chip" data-face-demo-action="${escapeHtml(item.action)}" aria-pressed="false">${escapeHtml(item.label)}</button>`
            )
            .join("")}
        </div>
      </div>`
  ).join("");

  return `
    <h3 class="mici-face-demo__head">
      <button id="btnMiciFaceDemoToggle" type="button" class="mici-face-demo__toggle tool-row" aria-expanded="false" aria-controls="miciFaceDemoBody">
        <span class="tool-row__badge tool-row__badge--face" aria-hidden="true"></span>
        <span id="miciFaceDemoTitle" class="tool-row__label">캐빈 시연</span>
        <span class="ui-chevron" aria-hidden="true"></span>
      </button>
    </h3>
    <div id="miciFaceDemoBody" class="mici-face-demo__body" hidden>
    <div class="mici-face-demo__intro">
      <p class="mici-face-demo__subtitle">오프로드 상태에서 기기(mici) 화면에 표정을 즉시 재생합니다</p>
      <button id="btnMiciFaceDemoStop" type="button" class="mici-face-demo__stop" data-face-demo-action="stop">시연 종료</button>
    </div>
    <p id="miciFaceDemoOnroadNotice" class="mici-face-demo__notice" role="status" hidden>주행 중(온로드)에는 안전을 위해 시연 모드가 비활성화됩니다.</p>
    <div class="mici-face-demo__groups">${groupsHtml}</div>
    <output id="miciFaceDemoStatus" class="mici-face-demo__status" role="status" aria-live="polite">대기 중</output>
    </div>
  `;
}

/** While the card is locked by driving, how often it looks whether the car is offroad again. */
const ONROAD_RECHECK_MS = 3000;

export function mountFaceDemo(root, options = {}) {
  if (!root) return null;
  const doc = options.document || root.ownerDocument || globalThis.document;
  const win = options.window || doc?.defaultView || globalThis.window;
  const fetchImpl = options.fetchImpl || globalThis.fetch;
  const bulkGetImpl = options.bulkGetImpl || (() => globalThis.bulkGet?.(["IsOnroad"]));
  const setTimer = options.setTimeoutImpl || globalThis.setTimeout.bind(globalThis);
  const clearTimer = options.clearTimeoutImpl || globalThis.clearTimeout.bind(globalThis);

  root.innerHTML = renderCardMarkup();

  const noticeEl = root.querySelector("#miciFaceDemoOnroadNotice");
  const statusEl = root.querySelector("#miciFaceDemoStatus");
  const toggleBtn = root.querySelector("#btnMiciFaceDemoToggle");
  const bodyEl = root.querySelector("#miciFaceDemoBody");
  const stopBtn = root.querySelector("#btnMiciFaceDemoStop");
  const chips = Array.from(root.querySelectorAll(".mici-face-demo__chip"));

  let onroad = false;
  let activeAction = "";
  let inFlight = false;
  let clearPlayingTimer = null;
  let recheckTimer = null;

  function cancelPlayingTimer() {
    if (clearPlayingTimer !== null) {
      clearTimer(clearPlayingTimer);
      clearPlayingTimer = null;
    }
  }

  function setStatus(text) {
    if (statusEl) statusEl.textContent = text;
  }

  function setActiveChip(action) {
    activeAction = action || "";
    for (const chip of chips) {
      const pressed = chip.dataset.faceDemoAction === activeAction;
      chip.setAttribute("aria-pressed", pressed ? "true" : "false");
      chip.classList.toggle("is-active", pressed);
    }
  }

  /** One pending look at a time, only while the locked card is open in front of the user. */
  function scheduleRecheck() {
    if (recheckTimer !== null) {
      clearTimer(recheckTimer);
      recheckTimer = null;
    }
    if (!onroad || bodyEl.hidden || doc?.hidden || !isToolsPageActive(doc)) return;
    recheckTimer = setTimer(() => {
      recheckTimer = null;
      // An unreadable state unlocks: the server still refuses every command while driving.
      return refreshOnroad({ unknownUnlocks: true });
    }, ONROAD_RECHECK_MS);
  }

  function setOnroadState(nextOnroad) {
    onroad = Boolean(nextOnroad);
    root.dataset.onroad = onroad ? "1" : "0";
    if (noticeEl) noticeEl.hidden = !onroad;
    for (const chip of chips) {
      chip.disabled = onroad;
    }
    if (stopBtn) stopBtn.disabled = onroad;
    if (onroad) {
      cancelPlayingTimer();
      setActiveChip("");
      setStatus("주행 중 — 시연 비활성화");
    } else if (!activeAction) {
      setStatus("오프로드 대기 중");
    }
    scheduleRecheck();
  }

  function setExpanded(expanded) {
    root.classList.toggle("is-open", expanded);
    bodyEl.hidden = !expanded;
    toggleBtn.setAttribute("aria-expanded", expanded ? "true" : "false");
  }

  async function readOnroad() {
    try {
      if (typeof bulkGetImpl === "function") {
        const values = await bulkGetImpl();
        if (values && Object.prototype.hasOwnProperty.call(values, "IsOnroad")) {
          const raw = values.IsOnroad;
          return raw === 1 || raw === "1" || raw === true;
        }
      }
    } catch {
      // Offline or previewing without a live backend: fall back to the home card.
    }
    const heroDrive = doc?.getElementById?.("nordicHero")?.dataset?.drive;
    if (heroDrive === "onroad") return true;
    if (heroDrive === "offroad" || heroDrive === "offline") return false;
    return null;
  }

  async function refreshOnroad({ unknownUnlocks = false } = {}) {
    const driving = await readOnroad();
    setOnroadState(driving ?? (onroad && !unknownUnlocks));
  }

  async function trigger(action) {
    if (!action || inFlight) return;
    if (onroad) {
      notifyToast("주행 중에는 시연 모드를 사용할 수 없습니다", "warn", 2200);
      return;
    }
    inFlight = true;
    try {
      const result = await sendFaceDemoAction(action, { fetchImpl });
      if (result.onroad) {
        setOnroadState(true);
        notifyToast("주행 중에는 시연 모드를 사용할 수 없습니다", "warn", 2200);
        return;
      }
      if (!result.ok) {
        setStatus(`전송 실패: ${result.error}`);
        notifyToast(`시연 실패: ${result.error}`, "error", 2200);
        return;
      }
      cancelPlayingTimer();
      if (action === "stop") {
        setActiveChip("");
        setStatus("시연 종료됨");
        notifyToast("캐빈 시연을 종료했습니다", "info", 1500);
      } else {
        const meta = ACTION_META.get(action);
        const label = meta?.label || action;
        const durationMs = meta?.durationMs || 3500;
        setActiveChip(action);
        setStatus(`재생 중: ${label}`);
        notifyToast(`${label} 시연 재생`, "info", 1500);
        clearPlayingTimer = setTimer(() => {
          clearPlayingTimer = null;
          if (activeAction === action && !onroad) {
            setActiveChip("");
            setStatus("오프로드 대기 중");
          }
        }, durationMs);
      }
    } catch (error) {
      const message = error?.message || String(error);
      setStatus(`연결 오류: ${message}`);
      notifyToast(`시연 요청 실패: ${message}`, "error", 2200);
    } finally {
      inFlight = false;
    }
  }

  toggleBtn.addEventListener("click", () => {
    setExpanded(bodyEl.hidden);
    if (bodyEl.hidden) scheduleRecheck();
    else refreshOnroad();
  });

  root.addEventListener("click", (event) => {
    const button = event.target?.closest?.("[data-face-demo-action]");
    if (!button || button.disabled) return;
    trigger(button.dataset.faceDemoAction);
  });

  const handlePageOrVisibility = () => {
    if (isToolsPageActive(doc) || onroad) {
      refreshOnroad();
    }
  };

  if (win && typeof win.addEventListener === "function") {
    win.addEventListener("carrot:pagechange", handlePageOrVisibility);
  }
  if (doc && typeof doc.addEventListener === "function") {
    doc.addEventListener("visibilitychange", () => {
      if (!doc.hidden) handlePageOrVisibility();
    });
  }

  refreshOnroad();

  return {
    refreshOnroad,
    setOnroadState,
    trigger,
    getActiveAction: () => activeAction,
    isOnroad: () => onroad,
  };
}

function autoMount() {
  const root = document.getElementById("miciFaceDemoCard");
  if (!root || root.dataset.faceDemoMounted === "1") return;
  root.dataset.faceDemoMounted = "1";
  mountFaceDemo(root);
}

if (typeof document !== "undefined") {
  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", autoMount, { once: true });
  } else {
    autoMount();
  }
}
