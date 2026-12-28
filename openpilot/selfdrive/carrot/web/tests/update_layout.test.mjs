import assert from "node:assert/strict";
import { existsSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import test from "node:test";
import { chromium } from "playwright-core";

const root = new URL("../", import.meta.url);
const executablePath = process.env.CHROMIUM_PATH || chromium.executablePath();
const skip = !process.env.CHROMIUM_PATH && !existsSync(executablePath) && "Set CHROMIUM_PATH to run the browser layout checks";
const base = { state: "ok", available: true, behind: 0, branch: "ccnc-hda1-rust", head: "ce8845685", staged_update: {} };
const ready = { staged_update: { ready: true, from_commit: base.head, target_commit: "fbfbfbfb0" } };
const errors = "서버에서 업데이트 파일을 내려받을 수 없습니다. 네트워크 연결 상태를 확인하고 잠시 후 다시 시도해 주세요.".repeat(3);
const busy = { state: "busy" };
const steps = {
  idle: {}, checking: {}, latest: {}, available: { behind: 12 },
  busy, p9: busy, p48: busy, p99: busy, p100: ready, ready, confirm: ready, restart: ready,
  offline: { available: false, request_error: "연결 끊김" },
  online: { head: "fbfbfbfb0" },
  trial: { auto_update: { status: "waiting", error_code: "trial_pending" } },
  diverged: { behind: 3, diverged: true },
  noUpstream: { state: "no_upstream" },
  error: { state: "error", error: errors },
  fetch: { state: "fetch_error", fetch_error: errors },
  auto: { auto_update: { status: "error", error: errors } },
  blocked: { ...ready, auto_update: { status: "reboot_blocked", error_code: "onroad" } },
  failed: { ...ready, auto_update: { status: "error", error_code: "reboot_monitor_failed", error: errors } },
  long: { branch: "긴버전명-" + "ccnc-hda1-rust-".repeat(9) },
  empty: { branch: "", head: "" }, unknown: { available: false }, end: {},
};

async function openDevice(browser, width, height) {
  const page = await browser.newPage({ viewport: { width, height }, locale: "ko-KR", reducedMotion: "reduce" });
  const manifest = readFileSync(new URL("generated/asset-manifest.json", root), "utf8");
  const html = readFileSync(new URL("index.html", root), "utf8")
    .replace('id="carrotAssetManifest" type="application/json">', match => match + manifest);
  const device = { page, git: base, job: {}, actions: [] };
  await page.route("**/*", async route => {
    const { pathname } = new URL(route.request().url());
    if (pathname === "/") return route.fulfill({ contentType: "text/html", body: html });
    if (pathname === "/api/tools/git_status") {
      await device.hold;
      return route.fulfill({ json: device.git });
    }
    if (pathname === "/api/tools/start") {
      const { action } = route.request().postDataJSON();
      device.actions.push(action);
      device.job = { id: "sample", action, status: "running", message: "업데이트 내려받는 중" };
      return route.fulfill({ json: { job_id: "sample" } });
    }
    if (pathname === "/api/tools/job") return route.fulfill({ json: device.job });
    if (pathname.startsWith("/api/")) {
      return route.fulfill({ json: { ok: true, state: "connected", jobs: [], routes: [], ready: true,
        values: { GitBranch: base.branch, GitCommit: base.head, DeviceType: "mici", LanguageSetting: "main_ko" },
        info: { identity: { device_type: "mici" }, software: { branch: base.branch, commit: base.head } } } });
    }
    const asset = new URL("." + pathname, root);
    if (!asset.href.startsWith(root.href)) return route.abort();
    const path = fileURLToPath(asset);
    return existsSync(path) ? route.fulfill({ path }) : route.abort();
  });
  await page.goto("http://carrot.test/");
  page.setDefaultTimeout(6000);
  await page.waitForFunction(() => window.CarrotToolsRuntime?.gitStatus?.state === "ok" && nordicHomeVersion.textContent);
  device.update = async patch => {
    device.git = { ...base, ...patch };
    await page.evaluate(() => refreshGitPullStatus({ force: true }));
  };
  return device;
}

async function visit(page, tab) {
  await page.evaluate(name => showPage(name), tab);
  await page.waitForFunction(name => document.body.dataset.page === name && !document.querySelector(".page-transitioning"), tab);
  await page.evaluate(() => document.fonts.ready);
}

function geometry() {
  const tools = document.body.dataset.page === "tools";
  const card = tools ? updateCard : nordicHomeUpdate;
  const rect = element => element.getBoundingClientRect();
  const box = rect(card);
  const next = [...card.parentNode.children].find(el => el.offsetHeight && rect(el).top > box.top);
  const actions = rect(!tools && !foldSync.hidden ? foldSync : card.querySelector(".nordic-update-actions"));
  const header = document.querySelector(tools ? ".nordic-device-header" : ".fold-home-header");
  return { top: rect(header).bottom, above: rect(document.querySelector(tools ? ".bento-temp" : ".nordic-unsent")).top,
    card: box.y, height: box.height, actions: actions.y, actionHeight: actions.height, below: next ? rect(next).top : box.bottom };
}

const sizes = [[390, 844], [555, 732], [680, 732], [820, 900], [1089, 688]];
for (const [width, height] of sizes) {
  test(`update geometry at ${width}×${height}`, { skip }, async t => {
    const browser = await chromium.launch({ executablePath });
    t.after(() => browser.close());
    const device = await openDevice(browser, width, height);
    const { page, update } = device;
    for (const tab of ["home", "tools"]) {
      await visit(page, tab);
      await update({});
      await page.evaluate(name => {
        if (name === "home") pageHome.scrollTop = pageHome.scrollHeight;
        else document.querySelector(".tools-scroll-stack").scrollTop += updateCard.getBoundingClientRect().y - 210;
      }, tab);
      let idle;
      for (const [id, patch] of Object.entries(steps)) {
        if (id === "checking") {
          // Home navigates to tools after checking. Measure its pending label in place.
          if (tab === "home") {
            await page.evaluate(() => { nordicCheckUpdate.textContent = getUIText("nordic_update_checking"); });
            assert.deepEqual(await page.evaluate(geometry), idle);
            continue;
          }
          let resolve;
          device.hold = new Promise(done => { resolve = done; });
          await page.evaluate(() => nordicDeviceUpdate.click());
          await page.waitForFunction(() => nordicDeviceUpdate.disabled);
          assert.deepEqual(await page.evaluate(geometry), idle);
          resolve();
          await page.waitForFunction(() => !nordicDeviceUpdate.disabled);
          continue;
        }
        if (tab === "tools" && id === "busy") {
          await Promise.all([
            page.waitForRequest(req => req.url().endsWith("/api/tools/start")),
            page.locator("#btnGitPull").evaluate(el => el.click()),
          ]);
          await page.waitForSelector("#toolsProgress:not([hidden])", { state: "attached" });
        }
        if (tab === "tools" && /^p\d/.test(id)) {
          device.job.progress = Number(id.slice(1));
          if (id === "p100") Object.assign(device.job, { done: true, status: "done", result: { ok: true } });
          else await page.waitForFunction(n => toolsMeta.textContent.includes(n + "%"), device.job.progress);
        }
        await update(patch);
        if (tab === "tools" && id === "p100") await page.waitForFunction(() => toolsProgress.hidden);
        if (tab === "tools" && id === "confirm") {
          await page.locator("#btnUpdateReboot").evaluate(el => el.click());
          await page.waitForSelector("#appDialogConfirm:visible");
        }
        if (tab === "tools" && id === "restart") {
          await Promise.all([
            page.waitForRequest(req => req.url().endsWith("/api/tools/start") && req.postDataJSON().action === "reboot"),
            page.locator("#appDialogConfirm").click(),
          ]);
          await page.waitForSelector('#btnUpdateReboot[aria-busy="true"]');
          Object.assign(device.job, { done: true, status: "done", result: { ok: true } });
        }
        await page.evaluate(({ name, version }) => {
          if (name === "home") nordicCheckUpdate.textContent = getUIText(CarrotToolsRuntime.updateView.hasUpdates ? "fold_updates" : "nordic_check_update");
          (name === "tools" ? deviceVersion : nordicHomeVersion).textContent = version;
        }, { name: tab, version: [device.git.branch, device.git.head.slice(0, tab === "tools" ? 8 : 7)].filter(Boolean).join(" · ") });
        const measured = await page.evaluate(geometry);
        idle ??= measured;
        assert.ok(idle.height > 0 && idle.actionHeight >= 44);
        assert.deepEqual(measured, idle, tab + " " + id);
      }
    }
    assert.deepEqual(device.actions, ["git_pull", "reboot"]);
  });
}

for (const [width, height] of sizes.slice(0, 2)) {
  test(`update details, actions and confirmation at ${width}`, { skip }, async t => {
    const browser = await chromium.launch({ executablePath });
    t.after(() => browser.close());
    const { page, update, actions } = await openDevice(browser, width, height);
    for (const lang of ["ko", "en", "zh"]) {
      await page.evaluate(code => setWebLanguage(code, { persist: false }), lang);
      let initial;
      for (const patch of [{}, steps.available, steps.diverged, ready]) {
        await update(patch);
        const dimensions = await page.evaluate(() => {
          nordicCheckUpdate.textContent = getUIText(CarrotToolsRuntime.updateView.hasUpdates ? "fold_updates" : "nordic_check_update");
          const button = [...nordicHomeUpdate.querySelectorAll(".btn")].find(el => el.offsetWidth);
          return [button.offsetWidth, button.offsetHeight, button.scrollWidth <= button.clientWidth, getComputedStyle(button).whiteSpace];
        });
        initial ??= dimensions[0];
        assert.deepEqual(dimensions, [initial, 44, true, "nowrap"], lang + JSON.stringify(patch));
      }
    }
    await page.evaluate(() => setWebLanguage("ko", { persist: false }));
    for (const tab of ["home", "tools"]) {
      if (tab === "tools") await visit(page, tab);
      await update({ ...ready, request_error: "https://user:test-value@example.invalid",
        auto_update: { status: "error", error_code: "reboot_monitor_failed", error: errors.repeat(10) + "\n<em>마지막 문장</em>" } });
      const detail = page.locator(tab === "home" ? "#homeUpdateDetail" : "#deviceUpdateDetail");
      assert.equal(await detail.textContent(), "⚠");
      await detail.scrollIntoViewIfNeeded();
      const before = await page.evaluate(geometry);
      await detail.click();
      await page.waitForSelector("#appDialogBody:visible");
      const body = page.locator("#appDialogBody");
      assert.match(await body.textContent(), /<em>마지막 문장<\/em>\nreboot_monitor_failed/);
      assert.doesNotMatch(await body.textContent(), /test-value/);
      assert.ok(await body.evaluate(el => {
        el.scrollTop = el.scrollHeight;
        return el.scrollTop > 0 && el.scrollTop + el.clientHeight >= el.scrollHeight - 1 && el.scrollWidth <= el.clientWidth;
      }));
      await page.locator("#appDialogConfirm").click();
      await page.waitForSelector("#appDialog", { state: "hidden" });
      assert.deepEqual(await page.evaluate(geometry), before);
    }
    for (const behind of [0, 2]) {
      await update({ diverged: true, behind });
      assert.equal(await page.locator("#btnGitPull").isVisible(), behind > 0);
      assert.ok(await page.locator("#btnGitForceSync").isVisible());
      assert.equal(await page.locator(".hybrid-steps [aria-current]").getAttribute("id"), behind ? "updateStep2" : "updateStep1");
    }
    await update(ready);
    await visit(page, "home");
    await page.locator("#nordicHomeReboot").click();
    await page.waitForFunction(() => document.body.dataset.page === "tools");
    assert.equal(await page.locator("#appDialog").isVisible(), false);
    for (const cancel of [true, false]) {
      await page.locator("#btnUpdateReboot").click();
      await page.waitForSelector("#appDialogConfirm:visible");
      if (!cancel) await update({ staged_update: { ready: true, target_commit: "changed" } });
      await page.locator(cancel ? "#appDialogCancel" : "#appDialogConfirm").click();
      await page.waitForFunction(() => !btnUpdateReboot.disabled);
      assert.deepEqual(actions, []);
    }
    await update({});
    await visit(page, "home");
    await page.locator("#nordicCheckUpdate").click();
    await page.waitForFunction(() => document.body.dataset.page === "tools");
  });
}

function toastGeometry() {
  const visiblePage = [...document.querySelectorAll("#swipeContainer > .page")].find(el => el.offsetHeight);
  const rect = el => {
    const { x, y, width, height } = el.getBoundingClientRect();
    return [x, y, width, height];
  };
  return [rect(visiblePage), rect(visiblePage.firstElementChild), rect(document.querySelector("nav.topbar"))];
}

for (const [width, height] of sizes.filter(([w]) => [390, 555, 1089].includes(w))) {
  test(`top notifications and driving warnings at ${width}`, { skip }, async t => {
    const browser = await chromium.launch({ executablePath });
    t.after(() => browser.close());
    const { page } = await openDevice(browser, width, height);
    const cdp = await page.context().newCDPSession(page);
    for (const inset of [0, 24]) {
      await cdp.send("Emulation.setSafeAreaInsetsOverride", { insets: { top: inset } });
      for (const tab of ["home", "setting", "logs", "tools", "terminal", "carrot", "replay"]) {
        if (tab !== "replay") await visit(page, tab);
        else await page.evaluate(() => {
          carrotStage.classList.add("is-replay", "is-replay-hud-visible");
          carrotReplayControls.hidden = false;
        });
        const driving = ["carrot", "replay"].includes(tab);
        const before = await page.evaluate(toastGeometry);
        const toast = page.locator("#appToastHost .app-toast");
        await page.evaluate(() => showAppToast("error", { tone: "error" }));
        assert.equal(await toast.getAttribute("role"), "alert");
        await page.evaluate(() => showAppToast("최신 안내"));
        await page.waitForSelector("#appToastHost .app-toast.is-visible:visible");
        assert.equal(await toast.getAttribute("role"), null);
        assert.equal(await toast.count(), 1);
        assert.equal(await page.locator("#appToastHost").getAttribute("aria-live"), "polite");
        assert.equal(await page.locator("#appToastHost").getAttribute("aria-atomic"), "false");
        const offset = (tab === "terminal" ? 104 : 0) + (width >= 850 ? 72 : 0);
        const replay = tab === "replay" ? (width <= 700 ? 48 : 52) : 0;
        assert.equal((await toast.boundingBox()).y, inset + offset + replay + 8, tab + " inset " + inset);
        assert.deepEqual(await page.evaluate(toastGeometry), before);
        if (tab === "replay") {
          const header = await page.locator(".carrot-replay-controls__header").boundingBox();
          assert.ok(header.y + header.height <= (await toast.boundingBox()).y);
        }
        if (driving) {
          assert.ok(await page.evaluate(() => {
            carrotOnroadAlert.hidden = false;
            carrotOnroadAlert.classList.add("is-visible", "alert-size--mid");
            carrotOnroadAlertText1.textContent = "전방을 주시하세요";
            const bottom = document.querySelector(".app-toast").getBoundingClientRect().bottom;
            return [document.querySelector(".chud-speed"), carrotOnroadAlertBox].every(el => el.getBoundingClientRect().top >= bottom);
          }));
          for (const name of ["alert-status--critical", "alert-size--full", "has-text2", "is-long-text1"]) {
            await page.evaluate(cls => carrotOnroadAlert.classList.add(cls), name);
            assert.equal(await toast.isVisible(), false);
            await page.evaluate(cls => carrotOnroadAlert.classList.remove(cls), name);
          }
          await page.evaluate(() => {
            carrotOnroadAlert.classList.remove("is-visible", "alert-size--mid");
            carrotOnroadAlert.hidden = true;
            carrotStage.classList.remove("is-replay", "is-replay-hud-visible");
            carrotReplayControls.hidden = true;
          });
        }
        if (tab === "terminal") {
          await page.evaluate(() => btnSupportTerminalOpen.click());
          await page.waitForSelector("#appDialog.app-dialog--support-terminal:visible");
          await page.evaluate(() => showAppToast("연결을 확인하세요.", { tone: "error" }));
          assert.ok(await page.evaluate(() => Number(getComputedStyle(appToastHost).zIndex) > Number(getComputedStyle(appDialog).zIndex)));
          await page.locator("#appDialogConfirm").click();
          await page.waitForSelector("#appDialog", { state: "hidden" });
        }
        await page.evaluate(() => CarrotUI.toast.dismiss({ immediate: true }));
        assert.deepEqual(await page.evaluate(toastGeometry), before);
      }
    }
  });
}

for (const [width, height] of sizes.slice(0, 2)) {
  test(`progress leaves controls usable at every scroll position at ${width}`, { skip }, async t => {
    const browser = await chromium.launch({ executablePath });
    t.after(() => browser.close());
    const device = await openDevice(browser, width, height);
    const { page } = device;
    await visit(page, "tools");
    await page.evaluate(() => CarrotToolsRuntime.logNotice("메타만 갱신", { clearProgress: false }));
    assert.equal(await page.locator("#toolsMeta").isVisible(), false);
    for (const position of [1, 0.5, 0]) {
      await page.evaluate(fraction => {
        const stack = document.querySelector(".tools-scroll-stack");
        stack.scrollTop = fraction * (stack.scrollHeight - stack.clientHeight);
      }, position);
      const initial = await page.evaluate(geometry);
      await page.evaluate(() => { void runTool("git_pull"); });
      await page.waitForFunction(() => !toolsMeta.hidden && toolsProgress.classList.contains("is-indeterminate"));
      assert.deepEqual(await page.evaluate(geometry), initial);
      await page.waitForRequest(req => req.url().includes("/api/tools/job?"));
      device.job.message = "업데이트 내려받는 중 ".repeat(10);
      for (const value of [9, 99, 100]) {
        device.job.progress = value;
        await page.waitForFunction(n => toolsMeta.textContent.includes(n + "%"), value);
        assert.deepEqual(await page.evaluate(geometry), initial);
        assert.equal(await page.locator("#btnUpdateReboot").isVisible(), false);
        assert.ok(await page.evaluate(() => {
          const rect = el => el.getBoundingClientRect();
          const meta = rect(toolsMeta);
          const count = rect(toolsMeta.querySelector(".tools-meta__progress"));
          const buttons = document.querySelectorAll(".nordic-device-header button, .bento-keys button");
          if (count.right > meta.right || toolsMeta.closest("[aria-live]")) return false;
          return [...buttons].every(button => {
            const box = rect(button);
            if (!box.width || box.bottom > innerHeight - 72 || button.closest(".bento-keys") && box.top < 72) return true;
            const hit = document.elementFromPoint(box.x + box.width / 2, box.y + box.height / 2);
            return button.contains(hit) && (box.left >= meta.right || box.top >= meta.bottom || box.bottom <= meta.top);
          });
        }));
      }
      if (position === 0) {
        await page.locator(".tools-meta__status").click();
        assert.equal(await page.locator("#btnToolsNotifications").getAttribute("aria-expanded"), "true");
        await page.evaluate(() => btnToolsNotifications.click());
        await page.waitForFunction(() => !pageTools.classList.contains("tools-log-expanded"));
      }
      Object.assign(device.job, { done: true, status: "done", result: { ok: true } });
      await page.waitForFunction(() => toolsProgress.hidden && toolsMeta.hidden);
      assert.deepEqual(await page.evaluate(geometry), initial);
    }
  });
}

test("guest terminal keeps approval and host absence above the console until replaced", { skip }, async t => {
  const browser = await chromium.launch({ executablePath });
  t.after(() => browser.close());
  const assets = readFileSync(new URL("../../../../rust/crates/carrot-server/src/support_terminal/assets.rs", root), "utf8");
  const files = new Map([...assets.matchAll(/\(\s*"([^"]+)",\s*"([^"]+)"/g)].map(m => [m[1], m[2]]));
  await Promise.all([sizes[0], sizes[1], sizes[4]].map(async ([width, height]) => {
    const page = await browser.newPage({ viewport: { width, height }, reducedMotion: "reduce" });
    page.setDefaultTimeout(6000);
    await page.route("**/*", route => {
      const file = files.get(new URL(route.request().url()).pathname.split("/").pop()) || "support_terminal/guest.html";
      return route.fulfill({ path: fileURLToPath(new URL(file, root)) });
    });
    let socket;
    await page.routeWebSocket("**/*", ws => {
      socket = ws;
      ws.onMessage(() => ws.send(JSON.stringify({ type: "auth_ok", owner_present: true, permission_mode: "approval" })));
    });
    await page.goto("http://carrot.test/");
    await page.locator("#pinInput").fill("000000");
    await page.locator("#connectBtn").click();
    await page.waitForSelector("#authForm[hidden]", { state: "attached" });
    const toast = page.locator("#commandNotice .app-toast.is-visible");
    const screen = page.locator("#terminalXterm");
    const before = await screen.boundingBox();
    const cdp = await page.context().newCDPSession(page);
    for (const [type, top] of [["command_waiting_approval", 0], ["owner_absent", 24]]) {
      await cdp.send("Emulation.setSafeAreaInsetsOverride", { insets: { top } });
      socket.send(JSON.stringify({ type }));
      await toast.waitFor();
      assert.equal((await toast.boundingBox()).y, 112 + top);
      if (!top) assert.deepEqual(await screen.boundingBox(), before);
      const pending = await toast.textContent();
      await page.waitForTimeout(2850);
      assert.equal(await toast.textContent(), pending);
      socket.send(JSON.stringify(type === "owner_absent" ? { type: "owner_presence", active: true } : { type: "command_approved" }));
      await page.waitForFunction(text => document.querySelector("#commandNotice .app-toast")?.textContent !== text, pending);
      await toast.waitFor({ state: "hidden" });
    }
  }));
});
