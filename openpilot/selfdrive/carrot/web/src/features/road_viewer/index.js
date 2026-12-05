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
export async function chooseRoadViewerVideos(segments = null, { initialOnlyUnuploaded = true, initialVideos = {} } = {}) {
  const options = { include_front: Boolean(initialVideos.include_front), include_wide: Boolean(initialVideos.include_wide) };
  if (segments) options.only_unuploaded = initialOnlyUnuploaded;
  const choices = [
    ['include_front', 'rv_high_quality_front', 'High-quality front video'],
    ['include_wide', 'rv_wide_video', 'Wide video'],
  ];
  const result = openAppDialog({
    mode: 'confirm',
    title: getUIText('rv_send', 'Send to Road Viewer'),
    html: true,
    messageHtml: (segments ? `<fieldset class="rv-scope"><legend>${escapeHtml(getUIText('v2_mode', 'Transfer mode'))}</legend>
      <label><input type="radio" name="rv-mode" id="rv-new"${initialOnlyUnuploaded ? " checked" : ""}>${escapeHtml(getUIText('v2_new', 'Send unsent files only'))}</label>
      <label><input type="radio" name="rv-mode" id="rv-all"${initialOnlyUnuploaded ? "" : " checked"}>${escapeHtml(getUIText('v2_all', 'Resend all files, including sent files'))}</label>
      </fieldset><p><label><input type="checkbox" checked disabled>${escapeHtml(getUIText('v2_base', 'Drive data and summary video'))} (rlog · qcamera)</label></p>` : '') +
      choices.map(([key, label, fallback]) => `<label class="rv-original"><input id="rv-${key}" type="checkbox"${options[key] ? " checked" : ""}>${escapeHtml(getUIText(label, fallback))} (${key === 'include_front' ? 'fcamera' : 'ecamera'})</label>`).join('') +
      (segments ? '<p id="rv-upload-summary" role="status"></p>' : ''),
    confirmLabel: segments ? getUIText('upload_send', 'Send') : getUIText('next', 'Next'),
  });
  // The shared dialog mounts synchronously and reuses its confirm button.
  const status = segments && document.getElementById('rv-upload-summary');
  const confirm = status && document.getElementById('appDialogConfirm');
  let summary = null;
  let revision = 0;
  let requests = Promise.resolve();
  function refreshSummary() {
    if (!status || !confirm) return;
    const current = ++revision;
    const isCurrent = () => current === revision && status.isConnected;
    confirm.disabled = true;
    summary = null;
    status.textContent = getUIText('loading', 'Loading...');
    // The backend handles one Road Viewer operation at a time. A queued
    // preview fetches only the latest choices after an in-flight fetch ends.
    requests = requests.then(async () => {
      if (!isCurrent()) return;
      try {
        const preview = await postJson('/api/road-viewer/summary', {
          segments, ...options,
        });
        if (!isCurrent()) return;
        summary = preview;
        const queued = preview.queued_files ?? preview.queued_segments;
        const message = getUIText("v2_counts", "Skip {skipped} · Send {queued} files", { skipped: preview.skipped_files ?? 0, queued });
        const unavailable = preview.skipped?.length
          ? getUIText('rv_skipped_segments', '{count} segments that are still recording or have a missing or unreadable log are left out.', { count: preview.skipped.length })
          : '';
        status.textContent = [message, unavailable].filter(Boolean).join(' · ');
        confirm.disabled = !queued;
      } catch (error) {
        if (isCurrent()) status.textContent = roadViewerError(error);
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
  refreshSummary();
  const accepted = await result;
  revision += 1;
  if (!accepted || (segments && !(summary?.queued_files ?? summary?.queued_segments))) return null;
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

export async function openRoadViewerWizard(source, { onlyUnuploaded = true, send, describeSegment = String, scope = "" } = {}) {
  const host = document.getElementById("hybridTransfer");
  if (!host) return;
  if (host.dataset.running === "true") {
    host.hidden = false;
    return;
  }
  const text = (key, fallback, vars) => getUIText(key, fallback, vars);
  const label = (key, fallback, vars) => escapeHtml(text(key, fallback, vars));
  const steps = [
    ["hybrid_transfer_select", "Drive and segments"],
    ["hybrid_transfer_scope", "Video and connection"],
    ["hybrid_transfer_review", "Review scope"],
    ["hybrid_transfer_result", "Transfer result"],
  ];
  const controller = new AbortController();
  host.wizardController?.abort();
  host.wizardController = controller;
  const { signal } = controller;
  const options = { only_unuploaded: onlyUnuploaded, include_front: false, include_wide: false };
  const selected = new Set();
  let segments = [];
  let step = 1;
  let pending = true;
  let error = "";
  let connection = "";
  let preview = null;
  let outcome;
  let retryId = null;
  let retrySegments = [];
  let cancelTransfer = null;
  const ordered = () => segments.filter(segment => selected.has(segment));
  const mayContinue = () => connection === "connected";
  const summaryLabel = () => [
    scope,
    text("hybrid_review_segments", "{count} segments", { count: selected.size }),
    "rlog", "qcamera",
    options.include_front && "fcamera",
    options.include_wide && "ecamera",
    connection && text("rv_state_" + connection, connection),
  ].filter(Boolean).join(" · ");
  const action = (id, title, disabled = false) =>
    `<button class="btn" type="button" data-wizard="${id}" ${disabled ? "disabled" : ""}>${escapeHtml(title)}</button>`;

  function render() {
    if (signal.aborted) return;
    const choices = [
      ["include_front", "rv_high_quality_front", "High-quality front video"],
      ["include_wide", "rv_wide_video", "Wide video"],
    ];
    const reviewCounts = preview && label("v2_counts", "Skip {skipped} · Send {queued} files", {
      skipped: preview.skipped_files ?? 0, queued: preview.queued_files ?? 0,
    });
    const title = label("rv_send", "Send to Road Viewer");
    const close = action("close", step === 4 && pending ? text("hybrid_background", "Run in background") : text("close", "Close"));
    let content = "";
    if (step === 1) {
      content = segments.length ? `<fieldset class="hybrid-transfer-segments"><legend>${label("hybrid_transfer_select", "Drive and segments")}</legend>
        ${segments.map((seg, index) => `<label><input type="checkbox" data-segment-index="${index}" ${selected.has(seg) ? "checked" : ""}> <span title="${escapeHtml(seg)}">${escapeHtml(describeSegment(seg))}</span></label>`).join("")}</fieldset>` : "";
    } else if (step === 2) {
      content = `<fieldset><legend>${label("v2_mode", "Transfer mode")}</legend>
        <label><input type="checkbox" data-wizard-option="only_unuploaded" ${options.only_unuploaded ? "checked" : ""}> ${label("v2_new", "Send unsent files only")}</label>
        ${choices.map(([key, name, fallback]) => `<label><input type="checkbox" data-wizard-option="${key}" ${options[key] ? "checked" : ""}> ${label(name, fallback)}</label>`).join("")}</fieldset>
        <div class="hybrid-actions hybrid-transfer-diagnostics" role="group" aria-label="${escapeHtml(text("rv_settings", "Road Viewer connection"))}">${action("originals", text("v2_originals", "Add originals · Resend"))}
        ${action("connection", text("rv_settings", "Road Viewer connection"))}
        ${action("check", text("hybrid_retry_connection", "Check again"), pending)}</div>`;
    } else if (step === 3) {
      content = preview ? `<strong>${reviewCounts}</strong>
        <p>${label("hybrid_review_segments", "{count} segments", { count: preview.queued_segments })} · ${escapeHtml(formatBytes(preview))}</p>
        ${preview.skipped?.length ? `<p>${label("rv_skipped_segments", "{count} unavailable segments", { count: preview.skipped.length })}</p>` : ""}
        ${preview.already_all_uploaded ? `<p>${label("rv_all_uploaded", "The selected files have already been sent.")}</p>` : ""}` : "";
    } else {
      if (pending) {
        content = `<progress id="hybridTransferProgress" max="100" aria-label="${escapeHtml(text("upload_progress_label", "Upload progress"))}"></progress>
          ${action("cancel-send", text("upload_cancel_action", "Cancel upload"), !cancelTransfer)}`;
      } else if (outcome?.already_all_uploaded) {
        content = `<p>${label("rv_all_uploaded", "The selected files have already been sent.")}</p>`;
      } else if (outcome?.canceled) {
        content = `<p>${label("upload_canceled", "Upload canceled")}</p>`;
      } else if (Number.isFinite(outcome?.total) && outcome.total > 0) {
        content = `<p>${label("upload_complete_count", "Upload complete {uploaded}/{total}", {
          uploaded: outcome.uploaded || 0, total: outcome.total,
        })}</p>${outcome.unconfirmed_files ? `<p>${label("rv_files_unconfirmed", "{count} files remain unconfirmed.", { count: outcome.unconfirmed_files })}</p>` : ""}`;
      } else if (!pending) {
        content = `<p>${label("hybrid_unconfirmed", "The result could not be confirmed.")}</p>`;
      }
    }
    host.innerHTML = `<div class="hybrid-search-head"><h3>${title}</h3>${step < 4 ? close : ""}</div>
      <div class="hybrid-transfer-main"><ol class="hybrid-steps">${steps.map(([key, fallback], index) => `<li ${index + 1 === step ? 'aria-current="step"' : index < step ? 'data-complete="true"' : ""}>${label(key, fallback)}</li>`).join("")}</ol>
      <p class="hybrid-transfer-summary" role="status" id="hybridTransferSummary">${escapeHtml(summaryLabel())}</p>
      ${error ? `<p class="hybrid-warning" role="alert">${escapeHtml(error)}</p>` : ""}
      ${pending ? `<p role="status">${label(step === 4 ? "log_uploading" : "loading", step === 4 ? "Uploading…" : "Loading…")}</p>` : ""}
      ${content}</div>
      <div class="hybrid-actions">
        ${step === 4 ? close : ""}
        ${step > 1 && step < 4 ? action("back", text("back", "Back"), pending) : ""}
        ${step <= 2 ? action("next", text("next", "Next"), pending || !selected.size || step === 2 && !mayContinue()) : ""}
        ${step === 3 ? action("send", text("upload_send", "Send"), pending || !preview?.queued_files) : ""}
        ${step === 4 && !pending && retryId ? action("retry", text("rv_retry", "Resume upload")) : ""}
        ${step === 4 && !pending && !retryId && (!outcome || outcome.ok === false) ? action("review", text("hybrid_transfer_review", "Review scope")) : ""}
      </div>`;
  }

  const formatBytes = value => {
    const amounts = (value.summaries || []).map(item => item.totalSize).filter(value => value != null && value !== "");
    return formatTransferBytes(amounts.length ? amounts.reduce((sum, value) => sum + Number(value), 0) : null);
  };

  async function readConnection() {
    connection = "";
    if (navigator.onLine === false) throw new Error(text("nordic_offline", "Device offline"));
    const status = await requestJson("/api/road-viewer/status", { cache: "no-store", signal });
    connection = status.state || "";
    if (["unreachable", "authentication_failed"].includes(connection)) {
      error = text("hybrid_previous_rv_error", "The previous transfer could not reach Road Viewer. Try again after restoring the connection.");
    }
  }

  async function review() {
    preview = null;
    await readConnection();
    if (!mayContinue()) {
      step = 2;
      return;
    }
    preview = await postJson("/api/road-viewer/summary", { segments: ordered(), ...options });
    if (!preview?.queued_files && !preview?.already_all_uploaded) {
      error = text("hybrid_no_files", "There are no available files in this scope.");
    }
  }

  async function transfer({ retry = false } = {}) {
    await readConnection();
    if (!mayContinue()) {
      step = 2;
      return;
    }
    step = 4;
    outcome = null;
    host.dataset.running = "true";
    render();
    try {
      const result = await send(retry ? retrySegments : ordered(), {
        destination: "road_viewer", confirm: false, reviewed: { ...options, summary: preview },
        onlyUnuploaded: retry ? false : options.only_unuploaded, retryJobId: retry ? retryId : null,
        showResult: false, showProgress: false, showSuccessToast: false, showErrorToast: false,
        onProgress(snapshot) {
          const meter = host.querySelector("#hybridTransferProgress");
          if (meter && Number.isFinite(snapshot?.progress)) meter.value = snapshot.progress;
        },
        onCancelAvailable(callback) {
          cancelTransfer = callback;
          const button = host.querySelector('[data-wizard="cancel-send"]');
          if (button) button.disabled = !callback;
        },
      });
      if ((host.hidden || !host.getClientRects?.().length) && result && !result.canceled) {
        globalThis.showAppToast?.(result.ok ? text("hybrid_transfer_done", "Transfer complete")
          : roadViewerError(result.error || "unavailable"), { tone: result.ok ? "default" : "error" });
      }
      if (result?.error === "retry_unavailable") {
        retryId = null;
        step = 3;
        options.only_unuploaded = true;
        await review();
        error = text("hybrid_retry_expired", "Resume data is unavailable. Review the remaining unsent files.");
      } else {
        outcome = result;
        retryId = result?.retry_job_id || null;
        retrySegments = retryId ? result.results.map(item => item.segment) : [];
        if (result?.error) error = roadViewerError(result.error);
      }
    } finally {
      delete host.dataset.running;
    }
  }

  async function changeStep(operation, fallbackStep = step) {
    pending = true;
    error = "";
    host.scrollTop = 0;
    render();
    try {
      await operation();
    } catch (failure) {
      if (!signal.aborted) {
        step = fallbackStep;
        error = failure.name === "AbortError" ? "" : roadViewerError(failure);
      }
    } finally {
      pending = false;
      if (!host.hidden) render();
    }
  }

  host.onchange = event => {
    const input = event.target;
    if (input.dataset.wizardOption) {
      options[input.dataset.wizardOption] = input.checked;
      preview = null;
      host.querySelector("#hybridTransferSummary").textContent = summaryLabel();
      return;
    }
    const segment = segments[Number(input.dataset.segmentIndex)];
    if (!segment) return;
    if (input.checked) selected.add(segment);
    else selected.delete(segment);
    const summary = host.querySelector("#hybridTransferSummary");
    summary.textContent = summaryLabel();
    const next = host.querySelector('[data-wizard="next"]');
    if (next) next.disabled = !selected.size;
  };
  host.onclick = async event => {
    const id = event.target.closest("[data-wizard]")?.dataset.wizard;
    if (id === "close") {
      host.hidden = true;
      if (!host.dataset.running) controller.abort();
      return;
    }
    if (id === "cancel-send" && cancelTransfer) {
      const cancel = cancelTransfer;
      if (await appConfirm(text("upload_cancel_confirm", "Cancel the upload?"))) {
        if (cancelTransfer === cancel) {
          try { await cancel(); }
          catch (failure) { error = roadViewerError(failure); render(); }
        }
      }
      return;
    }
    if (!id || pending) return;
    if (id === "originals") {
      const choice = await chooseRoadViewerVideos(null, { initialVideos: options });
      if (choice) {
        Object.assign(options, choice);
        preview = null;
        render();
      }
    } else if (id === "connection") {
      await openRoadViewerSettings();
      await changeStep(readConnection);
    } else if (id === "check") await changeStep(readConnection);
    else if (id === "back") {
      step -= 1;
      error = "";
      render();
    } else if (id === "next" && step === 1) {
      step = 2;
      await changeStep(readConnection);
    } else if (id === "next" || id === "review") {
      step = 3;
      await changeStep(review, 2);
    } else if (id === "send") await changeStep(transfer, 2);
    else if (id === "retry") await changeStep(() => transfer({ retry: true }), 4);
  };
  host.hidden = false;
  await changeStep(async () => {
    segments = [...new Set((typeof source === "function" ? await source() : source) || [])].filter(Boolean);
    segments.forEach(segment => selected.add(segment));
    if (!segments.length) error = text("no_selected_segments", "No segments selected.");
  }, 1);
}
