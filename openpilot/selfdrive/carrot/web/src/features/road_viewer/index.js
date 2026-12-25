// Road Viewer credentials and upload sessions are owned by the device backend.
export function roadViewerError(error) {
  const code = error?.payload?.error || error?.message || error;
  return getUIText(`rv_error_${code}`, getUIText("rv_error_upload_failed", "Road Viewer request failed. Check the connection and retry."));
}

export async function openRoadViewerSettings() {
  try {
    const status = await getJson("/api/road-viewer/status");
    const selected = await openAppDialog({
      mode: "choice", title: getUIText("rv_settings", "Road Viewer connection"), choiceLayout: "list",
      message: [getUIText(`rv_state_${status.state}`, status.state), status.url,
        status.error ? roadViewerError(status.error) : "",
        getUIText("rv_status_hint", "Connection status is updated when sending. Disconnect removes local credentials; revoke the device in Road Viewer to remove server access.")].filter(Boolean).join("\n\n"),
      choices: [
        { label: getUIText(status.url ? "rv_reconnect" : "rv_connect", status.url ? "Pair again / change URL" : "Connect"), value: "pair" },
        ...(status.state !== "disconnected" ? [{ label: getUIText("rv_disconnect", "Disconnect"), value: "disconnect", danger: true }] : []),
      ],
    });
    if (selected === "disconnect") {
      const yes = await appConfirm(getUIText("rv_disconnect_hint", "Stop Road Viewer uploads and remove saved credentials on this device?"));
      if (!yes) return false;
      await postJson("/api/road-viewer/disconnect", {});
      return false;
    }
    if (selected !== "pair") return status.state === "connected";
    const url = await appForm(getUIText("rv_url_hint", "Enter the HTTPS address, including the port. Do not include an API path."), {
      title: "Road Viewer URL", defaultValue: status.url, placeholder: "https://example.com:18443",
      onSubmit: (value) => {
        let parsed;
        try { parsed = new URL(value.trim()); } catch { throw new Error(roadViewerError("invalid_url")); }
        if (parsed.protocol !== "https:" || parsed.username || parsed.password || !["", "/"].includes(parsed.pathname) || parsed.search || parsed.hash) {
          throw new Error(roadViewerError("invalid_url"));
        }
      },
    });
    if (!url) return false;
    let connected = false;
    await appForm(getUIText("rv_pair_hint", "Generate a new pairing code in Road Viewer → External devices and enter it here."), {
      title: getUIText("rv_pair_code", "Pairing code"), inputType: "password", autocomplete: "off",
      confirmLabel: getUIText("rv_connect", "Connect"),
      onSubmit: async (code) => {
        try {
          await postJson("/api/road-viewer/pair", { url: url.trim(), code: code.trim() });
          connected = true;
        } catch (error) { throw new Error(roadViewerError(error)); }
      },
    });
    if (connected) showAppToast(getUIText("rv_state_connected", "Connected"));
    return connected;
  } catch (error) {
    showAppToast(roadViewerError(error), { tone: "error", duration: 5000 });
    return false;
  }
}

export function roadViewerNeedsPairing(state) {
  return ["disconnected", "re_pair_required", "revoked_or_unknown"].includes(state);
}

export async function ensureRoadViewerConnection() {
  try {
    const status = await getJson("/api/road-viewer/status");
    if (roadViewerNeedsPairing(status.state)) {
      return await openRoadViewerSettings();
    }
    return true;
  } catch (error) {
    showAppToast(roadViewerError(error), { tone: "error" });
    return false;
  }
}

// Keep only user-selected originals. Hashing/upload runs on the device; no video conversion here.
export async function chooseRoadViewerVideos(segments = null, { initialOnlyUnuploaded = true, initialVideos = {}, fixedScope = "", title } = {}) {
  const options = { include_front: Boolean(initialVideos.include_front), include_wide: Boolean(initialVideos.include_wide) };
  if (segments) options.only_unuploaded = initialOnlyUnuploaded;
  const defaultTitle = !fixedScope ? getUIText("rv_send", "Send to Road Viewer")
    : options.only_unuploaded ? getUIText("rv_send_unsent", "Send unsent segments only")
    : getUIText("rv_send_all", "Send all");
  const choices = [
    ['include_front', 'rv_high_quality_front', 'High-quality front video'],
    ['include_wide', 'rv_wide_video', 'Wide video'],
  ];
  const result = openAppDialog({
    mode: 'confirm',
    title: title ?? defaultTitle,
    html: true,
    messageHtml: (fixedScope ? `<p id="rv-upload-summary" class="rv-transfer-summary" role="status"></p>
      <p class="rv-transfer-mode">${escapeHtml(options.only_unuploaded
        ? getUIText("v2_new", "Send unsent files only")
        : getUIText("v2_all", "Resend all files, including sent files"))}</p>` : "") +
      (segments && !fixedScope ? `<fieldset class="rv-scope"><legend>${escapeHtml(getUIText('v2_mode', 'Transfer mode'))}</legend>
      <label><input type="radio" name="rv-mode" id="rv-new"${initialOnlyUnuploaded ? " checked" : ""}>${escapeHtml(getUIText('v2_new', 'Send unsent files only'))}</label>
      <label><input type="radio" name="rv-mode" id="rv-all"${initialOnlyUnuploaded ? "" : " checked"}>${escapeHtml(getUIText('v2_all', 'Resend all files, including sent files'))}</label>
      </fieldset>` : "") +
      (fixedScope ? `<fieldset class="rv-transfer-files"><legend>${escapeHtml(getUIText("rv_video_selection", "Choose videos to send"))}</legend>` : "") +
      (segments ? `<label class="rv-original"><input type="checkbox" checked disabled>${escapeHtml(getUIText('v2_base', 'Drive log and short video'))} (rlog · qcamera)</label>` : "") +
      choices.map(([key, label, fallback]) => `<label class="rv-original"><input id="rv-${key}" type="checkbox"${options[key] ? " checked" : ""}>${escapeHtml(getUIText(label, fallback))} (${key === 'include_front' ? 'fcamera' : 'ecamera'})</label>`).join('') +
      (fixedScope ? `</fieldset><p id="rv-picker-connection" role="status" hidden></p>
        <div class="rv-transfer-actions">
          <button type="button" id="rv-picker-settings" class="btn" hidden>${escapeHtml(getUIText("rv_settings", "Road Viewer connection"))}</button>
          <button type="button" id="rv-picker-retry" class="btn" hidden>${escapeHtml(getUIText("hybrid_retry_connection", "Check again"))}</button>
        </div>` : segments ? '<p id="rv-upload-summary" role="status"></p>' : ''),
    confirmLabel: segments ? getUIText('upload_send', 'Send') : getUIText('next', 'Next'),
  });
  // The shared dialog mounts synchronously and reuses its confirm button.
  const status = segments && document.getElementById('rv-upload-summary');
  const confirm = status && document.getElementById('appDialogConfirm');
  const connection = fixedScope && document.getElementById("rv-picker-connection");
  const settingsButton = connection && document.getElementById("rv-picker-settings");
  const retryButton = connection && document.getElementById("rv-picker-retry");
  let summary = null;
  let targets = typeof segments === "function" ? null : segments;
  let settings;
  let revision = 0;
  let requests = Promise.resolve();
  function refreshSummary() {
    if (!status || !confirm) return;
    const current = ++revision;
    const isCurrent = () => current === revision && status.isConnected;
    confirm.disabled = true;
    summary = null;
    status.textContent = fixedScope
      ? `${fixedScope} · ${getUIText("loading", "Loading...")}`
      : getUIText('loading', 'Loading...');
    if (connection) {
      connection.hidden = true;
      settingsButton.hidden = true;
      retryButton.hidden = true;
    }
    // The backend handles one Road Viewer operation at a time. A queued
    // preview fetches only the latest choices after an in-flight fetch ends.
    requests = requests.then(async () => {
      if (!isCurrent()) return;
      try {
        if (connection) {
          const { state, error } = await getJson("/api/road-viewer/status");
          if (!isCurrent()) return;
          // Older servers cache clock skew as an authentication failure.
          // Starting a transfer signs a new request with the current time.
          if (state !== "connected" && !(state === "authentication_failed" && error === "stale_timestamp")) {
            status.textContent = fixedScope;
            connection.textContent = getUIText(`rv_state_${state}`, roadViewerError("unavailable"));
            connection.hidden = false;
            settingsButton.hidden = false;
            retryButton.hidden = false;
            return;
          }
        }
        if (!targets) targets = [...new Set(await segments())].filter(Boolean);
        if (!isCurrent()) return;
        if (!targets.length) {
          status.textContent = `${fixedScope} · ${getUIText("hybrid_no_files", "There are no available files in this scope.")}`;
          return;
        }
        const preview = await postJson('/api/road-viewer/summary', {
          segments: targets, ...options,
        });
        if (!isCurrent()) return;
        summary = preview;
        const queued = preview.queued_files ?? preview.queued_segments;
        const message = getUIText("v2_counts", "Skip {skipped} · Send {queued} files", { skipped: preview.skipped_files ?? 0, queued });
        const unavailable = preview.skipped?.length
          ? getUIText('rv_skipped_segments', '{count} segments that are still recording or have a missing or unreadable log are left out.', { count: preview.skipped.length })
          : '';
        status.textContent = [
          fixedScope,
          fixedScope && getUIText("hybrid_review_segments", "{count} segments", { count: targets.length }),
          queued ? message : getUIText(preview.already_all_uploaded ? "rv_all_uploaded" : "hybrid_no_files",
            preview.already_all_uploaded ? "The selected files have already been sent." : "There are no available files in this scope."),
          fixedScope && queued > 0 && formatTransferBytes((preview.summaries || []).reduce((total, item) => total + (Number(item.totalSize) || 0), 0)),
          unavailable,
        ].filter(Boolean).join(' · ');
        confirm.disabled = !queued;
      } catch (error) {
        if (!isCurrent()) return;
        status.textContent = roadViewerError(error);
        if (retryButton) retryButton.hidden = false;
        if (settingsButton && connection) settingsButton.hidden = false;
      }
    });
  }
  if (segments) {
    for (const id of ['rv-new', 'rv-all']) {
      document.getElementById(id)?.addEventListener('change', () => {
        options.only_unuploaded = id === 'rv-new';
        refreshSummary();
      });
    }
  }
  for (const [key] of choices) {
    const input = document.getElementById(`rv-${key}`);
    input?.addEventListener('change', () => {
      options[key] = input.checked;
      refreshSummary();
    });
  }
  if (settingsButton) {
    settingsButton.onclick = () => { settings = openRoadViewerSettings(); };
    retryButton.onclick = refreshSummary;
  }
  refreshSummary();
  const accepted = await result;
  revision += 1;
  if (settings) {
    await settings;
    return chooseRoadViewerVideos(segments, { initialOnlyUnuploaded, initialVideos: options, fixedScope, title });
  }
  if (!accepted || (segments && !(summary?.queued_files ?? summary?.queued_segments))) return null;
  if (fixedScope) return { ...options, summary, segments: targets };
  return segments ? { ...options, summary } : options;
}

// The review and the start use the same segment order and file switches.
export function formatTransferBytes(value) {
  if (value == null || value === "") return "—";
  const bytes = Number(value);
  if (!Number.isFinite(bytes) || bytes < 0) return "—";
  if (bytes < 1024) return `${Math.round(bytes)} B`;
  const units = ["KiB", "MiB", "GiB"];
  let amount = bytes / 1024;
  let unit = 0;
  while (amount >= 1024 && unit < units.length - 1) {
    amount /= 1024;
    unit++;
  }
  return `${amount.toFixed(1)} ${units[unit]}`;
}
