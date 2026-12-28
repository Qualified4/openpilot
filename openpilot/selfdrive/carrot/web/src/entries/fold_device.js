// Both surfaces share the existing tools, confirmations and model polling loop.
export function mountDeviceSummary(onError) {
  const each = (selector, paint) => document.querySelectorAll(selector).forEach(paint);
  const put = (selector, value) => each(selector, el => { el.textContent = value || "—"; });
  const openTools = id => {
    if (CURRENT_PAGE !== "tools") showPage("tools", true);
    const target = document.getElementById(id);
    target?.scrollIntoView({ block: "center" });
    return target;
  };
  each(".fold-home .fold-device", host => host.append(document.getElementById("foldDeviceTemplate").content.cloneNode(true)));
  each(".fold-bell", button => button.onclick = () => {
    const wasTools = CURRENT_PAGE === "tools";
    const target = openTools("btnToolsNotifications");
    if (wasTools || target?.getAttribute("aria-expanded") !== "true") target?.click();
  });
  each(".fold-demo", button => button.onclick = () => {
    if (CURRENT_PAGE !== "tools") showPage("tools", true);
    const toggle = document.getElementById("btnMiciFaceDemoToggle");
    if (toggle?.getAttribute("aria-expanded") !== "true") toggle?.click();
    document.getElementById("miciFaceDemoCard").scrollIntoView({ block: "start" });
  });
  each(".fold-model, .fold-egpu", button => button.onclick = async () => {
    if (CURRENT_PAGE !== "tools") showPage("tools", true);
    if (!document.getElementById("btnChangeModel")) await window.CarrotEgpuModel.refresh();
    if (CURRENT_PAGE === "tools") {
      const target = document.getElementById("btnChangeModel");
      if (target) {
        target.click();
        if (button.matches(".fold-egpu")) openTools("egpuModelCard");
      } else showAppToast(getUIText("hybrid_unknown"));
    }
  });
  each(".fold-vpn", button => button.onclick = async () => {
    try {
      showPage("setting", true);
      await switchSettingTab("device");
      if (CURRENT_PAGE !== "setting" || getCurrentSettingTab() !== "device") return;
      await selectDeviceGroup("Developer", true);
      document.querySelector('[data-param="TailscaleEnabled"]')?.scrollIntoView({ block: "center" });
    } catch (error) { onError(error); }
  });
  document.getElementById("foldSettings").onclick = () => showPage("setting", true);
  document.getElementById("foldSync").onclick = () => {
    const button = openTools("btnGitForceSync");
    if (button && !button.hidden) button.click();
  };

  function paintModel(status) {
    const model = window.CarrotEgpuModel;
    const label = model.activeModelName(status);
    const stage = status?.state;
    const percent = stage === "downloading" ? status.progress : stage === "recovering" ? status.egpu_progress : null;
    const progress = Number.isFinite(percent) ? Math.max(0, Math.min(100, Math.round(percent))) : null;
    put(".fold-model span", label && label + " · " + (status.active ? "eGPU" : getUIText("fold_internal")));
    put(".fold-services .fold-egpu span", status && model.modelDisplayName(status));
    const state = !status ? "—" : !status.available ? getUIText("nordic_egpu_offline")
      : ["installed", "compiled"].includes(stage) && !status.active ? getUIText("fold_standby")
      : status.active && ["compiled", "installed"].includes(stage) ? getUIText("nordic_egpu_active")
      : getUIText("egpu_model_" + stage, getUIText("nordic_egpu_standby"));
    put(".fold-egpu strong", progress !== null && stage === "downloading" ? state + " · " + progress + "%" : state);
    each(".fold-egpu", button => {
      button.disabled = !status?.available;
      const bar = button.querySelector("progress");
      bar.hidden = progress === null;
      bar.value = progress ?? 0;
    });
  }
  window.addEventListener("carrot:egpustatus", event => paintModel(event.detail));

  let socket, retry, stale, vpnTimer, generation = 0;
  const wide = matchMedia("(min-width: 850px)");
  // The arc covers 20-100 °C, clockwise from the lower left.
  function paintGauge(temp) {
    const count = 33;
    const lit = temp === null ? 0 : Math.round(count * Math.max(0, Math.min(1, (temp - 20) / 80)));
    const ticks = Array.from({ length: count }, (_, i) => {
      const angle = (-210 + i * 240 / (count - 1)) * Math.PI / 180;
      const [x, y] = [Math.cos(angle), Math.sin(angle)];
      const at = radius => `${(80 + x * radius).toFixed(1)} ${(78 + y * radius).toFixed(1)}`;
      return `<path ${i < lit ? 'class="lit" ' : ""}d="M${at(58)}L${at(72)}"/>`;
    });
    each(".bento-gauge svg", svg => { svg.innerHTML = ticks.join(""); });
  }
  function paintMetrics(state) {
    const temps = state?.cpuTempC?.filter(Number.isFinite) || [];
    const loads = state?.cpuUsagePercent?.filter(n => n >= 0 && n <= 100) || [];
    const temp = temps.length ? Math.round(Math.max(...temps)) : null;
    put(".fold-hardware .fold-temp", temp !== null && temp + "°C");
    put(".bento-temp .fold-temp", temp !== null && String(temp));
    paintGauge(temp);
    each(".bento-cores", chart => chart.replaceChildren(...(loads.length ? loads : Array(8).fill(0)).map(load => {
      const core = document.createElement("i");
      core.style.setProperty("--load", Math.round(load / 10) * 10 + "%");
      return core;
    })));
    put(".fold-load", loads.length && Math.round(loads.reduce((a, b) => a + b, 0) / loads.length) + "%");
    each(".fold-hardware i[aria-hidden]", chart => chart.replaceChildren(...loads.map(load => {
      const bar = document.createElement("span");
      bar.style.setProperty("--load", load + "%");
      return bar;
    })));
  }
  window.paintFoldIdentity = type => {
    put(".fold-name", type?.toLowerCase() === "mici" ? "comma 4" : type);
    put(":is(.fold-device, .bento-device) .fold-connection", getUIText(type ? "fold_connected" : "nordic_offline"));
    each(":is(.fold-device, .bento-device) .fold-connection", el => el.classList.toggle("online", !!type));
  };
  const image = document.querySelector(".fold-car img");
  const fallback = () => { image.parentElement.hidden = true; };
  image.addEventListener("error", fallback);
  if (image.complete && !image.naturalWidth) fallback();
  function sync() {
    const current = ++generation;
    clearTimeout(retry);
    clearTimeout(stale);
    clearInterval(vpnTimer);
    socket?.close();
    paintMetrics(null);
    if (document.hidden || !(CURRENT_PAGE === "tools" || CURRENT_PAGE === "home" && wide.matches)) return;
    async function updateVpn() {
      const status = await getJson("/api/tailscale").catch(() => null);
      if (current !== generation) return;
      const connected = status?.enabled && status.running && status.backend_state === "Running";
      put(".fold-vpn strong", connected ? getUIText("fold_connected") : status ? tailscaleDescription(status) : getUIText("hybrid_unknown"));
      each(".fold-vpn", el => el.classList.toggle("online", !!connected));
    }
    updateVpn();
    vpnTimer = setInterval(updateVpn, 15000);
    function connect() {
      const protocol = location.protocol === "https:" ? "wss:" : "ws:";
      socket = new WebSocket(protocol + "//" + location.host + "/ws/raw/deviceState");
      socket.binaryType = "arraybuffer";
      socket.onmessage = ({ data }) => {
        if (current !== generation || typeof data === "string") return;
        try {
          paintMetrics(window.CarrotRawCapnp.decodeDeviceMetrics(data));
          clearTimeout(stale);
          stale = setTimeout(() => paintMetrics(null), 10000);
        } catch { paintMetrics(null); }
      };
      socket.onclose = () => {
        if (current !== generation) return;
        paintMetrics(null);
        retry = setTimeout(connect, 10000);
      };
    }
    connect();
  }
  window.addEventListener("carrot:pagechange", sync);
  window.addEventListener("carrot:languagechange", sync);
  document.addEventListener("visibilitychange", sync);
  wide.addEventListener("change", sync);
  return paintModel;
}
