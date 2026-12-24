"use strict";

/* ── Params helpers ───────────────────────────────────── */
async function bulkGet(names) {
  const q = encodeURIComponent(names.join(","));
  const j = await getJson("/api/params_bulk?names=" + q);
  return j.values || {};
}

// Every parameter write in the app goes through here, so this is where the
// shared commit rules live: the value the server reports back is the one that
// wins, and each write says where it came from so the change history can tell
// a mis-tap apart from a profile apply or a steering-wheel button.
let paramCommitter = null;

function getParamCommitter() {
  if (!paramCommitter) {
    paramCommitter = window.CarrotParamCommit.create({
      postJson,
      dispatchEvent: (result) => {
        window.dispatchEvent(new CustomEvent("carrot:paramchange", {
          detail: { name: result.name, value: result.value, source: result.source },
        }));
      },
    });
  }
  return paramCommitter;
}

async function writeParam(name, value, options) {
  if (name === "DriverMonitoringMode" && Number(value) === 1) {
    const accepted = await appConfirm(getUIText("dm_experimental_warning",
      "Experimental driver monitoring may violate applicable law. Use only for experiments in a controlled test environment. Public-road legality and safety are not assured. Enable for experimental use only?"));
    if (!accepted) throw new Error(getUIText("dm_experimental_cancelled", "Experimental mode was not enabled."));
  }
  return getParamCommitter().commit(name, value, options);
}

async function setParam(name, value, options) {
  await writeParam(name, value, options);
  return true;
}

// What the device holds now, for a screen whose write failed. Undefined when it
// cannot be read either.
async function readStoredParam(name) {
  try {
    return (await bulkGet([name]))[name];
  } catch {
    return undefined;
  }
}

// Names every setting a restore or a profile could not store.
async function showUnsavedSettings(result) {
  const failed = Number(result?.fail_cnt || 0);
  if (!failed) return false;
  const names = (result.fails || []).map((entry) => String(entry?.key || "")).filter(Boolean);
  const count = getUIText("settings_not_saved", "{saved} saved, {failed} could not be saved.", {
    saved: Number(result.ok_cnt || 0),
    failed,
  });
  await appAlert([count, ...names].join("\n"), {
    title: getUIText("settings_not_saved_title", "Settings not saved"),
  });
  return true;
}


/* ── Generic fetch wrappers ─────────────────────────── */
function buildApiError(response, payload) {
  const friendly = (typeof friendlyError === "function") ? friendlyError(payload) : null;
  const message = friendly || payload?.error || payload?.out || `HTTP ${response.status}`;
  const error = new Error(message);
  error.status = response.status;
  error.payload = payload || null;
  error.errorCode = payload?.error_code || null;
  error.errorDetail = payload?.error_detail || null;
  return error;
}

async function readJsonResponse(response) {
  const text = await response.text();
  if (!text) return {};
  try {
    return JSON.parse(text);
  } catch (e) {
    return {
      ok: false,
      error: text.slice(0, 500) || `HTTP ${response.status}`,
      error_code: "INVALID_JSON_RESPONSE",
    };
  }
}

async function requestJson(url, options = {}) {
  const response = await fetch(url, options);
  const payload = await readJsonResponse(response);
  if (!response.ok || payload?.ok === false) {
    throw buildApiError(response, payload);
  }
  return payload;
}

async function postJson(url, bodyObj, { signal } = {}) {
  return requestJson(url, {
    method: "POST",
    signal,
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(bodyObj || {})
  });
}

async function getJson(url, { signal } = {}) {
  return requestJson(url, { cache: "no-store", signal });
}

function waitMs(ms) {
  return new Promise((resolve) => setTimeout(resolve, ms));
}
