import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

// Just enough DOM for the card head and body renderers.
class Node {
  constructor(tag) {
    this.tag = tag;
    this.children = [];
    this.attributes = {};
    this.dataset = {};
    this.style = {};
    this.className = "";
    this.text = "";
    this.parent = null;
    const node = this;
    this.classList = {
      add: (name) => { if (!node.classes().includes(name)) node.className = `${node.className} ${name}`.trim(); },
      toggle: (name, on) => {
        const has = node.classes().includes(name);
        if (on === undefined ? !has : on) node.classList.add(name);
        else node.className = node.classes().filter((value) => value !== name).join(" ");
      },
      contains: (name) => node.classes().includes(name),
    };
  }
  classes() { return this.className.split(/\s+/).filter(Boolean); }
  get firstChild() { return this.children[0] || null; }
  get textContent() { return this.text + this.children.map((child) => child.textContent).join(""); }
  set textContent(value) { this.children = []; this.text = String(value); }
  setAttribute(name, value) { this.attributes[name] = String(value); }
  getAttribute(name) { return this.attributes[name] ?? null; }
  appendChild(child) { child.parent = this; this.children.push(child); return child; }
  insertBefore(child, ref) {
    child.parent = this;
    const index = ref ? this.children.indexOf(ref) : -1;
    if (index < 0) this.children.push(child);
    else this.children.splice(index, 0, child);
    return child;
  }
  replaceChildren() { this.children = []; this.text = ""; }
  remove() { if (this.parent) this.parent.children = this.parent.children.filter((child) => child !== this); }
  querySelector(selector) {
    const name = selector.replace(/^\./, "");
    for (const child of this.children) {
      if (child.classes().includes(name)) return child;
      const found = child.querySelector(selector);
      if (found) return found;
    }
    return null;
  }
  toString() {
    const attrs = [
      this.className && `class="${this.className}"`,
      ...Object.entries(this.dataset).map(([key, value]) => `data-${key}="${value}"`),
      ...Object.entries(this.attributes).map(([key, value]) => `${key}="${value}"`),
      this.style.width && `style="width:${this.style.width}"`,
    ].filter(Boolean).join(" ");
    return `<${this.tag}${attrs ? ` ${attrs}` : ""}>${this.text}${this.children.join("")}</${this.tag}>`;
  }
}

function notifications(language = "en") {
  let strings;
  const window = { CarrotTranslations: { register(_language, value) { strings = value.strings; } } };
  const context = vm.createContext({
    window,
    document: { createElement: (tag) => new Node(tag) },
    getUIText(key, fallback, vars = {}) {
      return String(strings[key] ?? fallback).replace(/\{(\w+)\}/g, (_, key) => vars?.[key] ?? `{${key}}`);
    },
    getActionLabel: () => ({ running: "Updating", done: "Updated", failed: "Update failed" }),
  });
  vm.runInContext(readFileSync(new URL(`../js/translations/${language}.js`, import.meta.url), "utf8"), context);
  const source = readFileSync(new URL("../src/features/tools/notifications.js", import.meta.url), "utf8")
    .replace('import { getToolCommandPreview, renderToolsMeta } from "./runtime.js";', "")
    .replace("  global.CarrotToolsNotifications = {", "  global.contract = { makeJobEntry, renderSummaryBody, syncStatusIcon, stageFailureLine };\n  global.CarrotToolsNotifications = {");
  vm.runInContext(source, context);
  return window.contract;
}

function card(view, job) {
  const entry = view.makeJobEntry(job, 0);
  const head = new Node("span");
  head.className = "tools-console-log__cardHead";
  view.syncStatusIcon(head, entry);
  const body = new Node("span");
  view.renderSummaryBody(body, entry);
  return { entry, head, body };
}

const progressLines = [
  "Fetching origin",
  "Runtime install progress: Runtime update: checking release",
  "Runtime install progress: Runtime update: downloading changed files 3/14 18% (9.6/52.8 MB)",
  "Runtime install progress: Runtime update: downloading changed files 8/14 49% (25.9/52.8 MB)",
  "Runtime install progress: Runtime update: downloading changed files 12/14 72% (38.3/52.8 MB)",
  "Runtime install progress: Runtime update: downloading 2/5 files 50%",
].join("\n");

function running(extra = {}) {
  return {
    id: "pull",
    action: "git_pull",
    status: "running",
    log: progressLines,
    message: "downloading changed files 12/14 72% (38.3/52.8 MB)",
    progress: 72,
    ...extra,
  };
}

test("many installer progress lines show as one line holding the newest step", () => {
  const { entry, head, body } = card(notifications(), running());
  assert.equal(entry.summary, "Downloading changed files 12/14 · 38.3/52.8 MB");
  assert.deepEqual({ ...entry.progress }, { text: "Downloading changed files 12/14 · 38.3/52.8 MB", percent: 72 });
  assert.ok(!entry.text.includes("Runtime install progress"), entry.text);
  assert.equal(entry.text, "> git pull\nFetching origin");
  assert.equal(String(body),
    '<span><span class="tools-console-log__progress">'
    + '<span class="tools-console-log__progressText">Downloading changed files 12/14 · 38.3/52.8 MB</span>'
    + '<span class="tools-console-log__progressTrack" role="progressbar" aria-valuemin="0" aria-valuemax="100" aria-valuenow="72">'
    + '<span class="tools-console-log__progressBar" style="width:72%"></span></span>'
    + '<span class="tools-console-log__progressPercent">72%</span></span></span>');
  assert.equal(String(head), '<span class="tools-console-log__cardHead"><span class="tools-console-log__status" data-status="running" role="img" aria-label="Updating"></span></span>');
});

test("Korean UI reads the in-place progress line in Korean", () => {
  const { entry, body } = card(notifications("ko"), running());
  assert.equal(entry.progress.text, "바뀐 파일 내려받는 중 12/14개 · 38.3/52.8 MB");
  assert.ok(body.textContent.startsWith("바뀐 파일 내려받는 중 12/14개 · 38.3/52.8 MB"));
  assert.ok(body.textContent.endsWith("72%"));
});

test("progress lines only in the log still give one line, and the old installer line is dropped too", () => {
  const view = notifications();
  const { entry } = card(view, running({ message: "", progress: 0, log: progressLines }));
  assert.deepEqual({ ...entry.progress }, { text: "Downloading 2/5 files", percent: 50 });
  assert.equal(entry.text, "> git pull\nFetching origin");
  const step = card(view, running({ message: "verifying files", progress: 0, log: "Runtime install progress: Runtime update: verifying files" }));
  assert.equal(step.entry.progress.percent, null);
  assert.equal(step.entry.text, "> git pull\nVerifying files");
  assert.ok(step.body.querySelector(".tools-console-log__progressTrack").classList.contains("is-indeterminate"));
});

test("running never shows an error mark; done and failed are distinct", () => {
  const view = notifications();
  const runningHead = card(view, running()).head.querySelector(".tools-console-log__status");
  assert.equal(runningHead.dataset.status, "running");
  assert.equal(runningHead.textContent, "");

  const done = card(view, { id: "pull", action: "git_pull", status: "done", log: progressLines, result: { ok: true, staged: true, reboot_required: true, out: `${progressLines}\nRuntime delta install: reused 838 files, downloaded 14 files (52800000 bytes)` } });
  assert.equal(String(done.head.querySelector(".tools-console-log__status")), '<span class="tools-console-log__status" data-status="done" role="img" aria-label="Updated">✓</span>');
  assert.equal(done.entry.progress, null);
  assert.ok(!done.entry.text.includes("Runtime install progress"));

  const failedJob = { id: "pull", action: "git_pull", status: "failed", result: { ok: false, staged: false, reboot_required: false, out: `${progressLines}\nruntime installer: insufficient disk space for the update\nRuntime install progress: Runtime update: verifying files` } };
  const failed = card(view, failedJob);
  assert.equal(String(failed.head.querySelector(".tools-console-log__status")), '<span class="tools-console-log__status" data-status="failed" role="img" aria-label="Update failed">!</span>');
  assert.equal(view.stageFailureLine(failedJob), "runtime installer: insufficient disk space for the update");
  assert.equal(failed.entry.summary, "Update failed: runtime installer: insufficient disk space for the update");
  assert.equal(failed.body.textContent, failed.entry.summary);
});

test("the head's state mark follows the job from running to done", () => {
  const view = notifications();
  const head = new Node("span");
  view.syncStatusIcon(head, view.makeJobEntry(running(), 0));
  view.syncStatusIcon(head, view.makeJobEntry({ ...running(), status: "done", result: { ok: true } }, 0));
  assert.equal(head.children.length, 1);
  assert.equal(head.firstChild.dataset.status, "done");
  view.syncStatusIcon(head, { status: "done", isNotice: true });
  assert.equal(head.children.length, 0);
});

test("the git pull badge shows waiting, not X, while this page's update runs", () => {
  const source = readFileSync(new URL("../src/features/tools/runtime.js", import.meta.url), "utf8");
  const start = source.indexOf("function renderGitPullStatus(");
  const end = source.indexOf("async function refreshGitPullStatus(", start);
  const elements = new Map();
  const document = {
    getElementById(id) {
      if (!elements.has(id)) elements.set(id, { classList: { toggle() {} }, dataset: {}, removeAttribute() {} });
      return elements.get(id);
    },
  };
  const jobs = [{ id: "pull", action: "git_pull", status: "running" }];
  const render = new Function("document", "getUIText", "toolsNotificationJobs", `${source.slice(start, end)}; return renderGitPullStatus;`)(document, (_, fallback) => fallback, jobs);
  render({ state: "error", behind: 0, error: "not a git repository" });
  assert.equal(elements.get("gitPullBadge").dataset.state, "waiting");
  assert.equal(elements.get("gitPullBadge").textContent, "…");
  jobs[0].status = "failed";
  render({ state: "error", behind: 0, error: "not a git repository" });
  assert.equal(elements.get("gitPullBadge").dataset.state, "error");
  assert.equal(elements.get("gitPullBadge").textContent, "X");
});
