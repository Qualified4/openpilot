import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import { runInNewContext } from "node:vm";

const source = readFileSync(new URL("../src/entries/nordic.js", import.meta.url), "utf8");
const refreshSource = source.slice(
  source.indexOf("async function refreshNordicDevice()"),
  source.indexOf("const themeMode"),
);

const cases = [
  ["active Wi-Fi takes precedence over the modem", { wifi: [
    { connected: false, ssid: "Previous" },
    { connected: true, ssid: "Car Wi-Fi" },
  ] }, { technology: "LTE" }, "Wi-Fi · Car Wi-Fi"],
  ["active Wi-Fi without an SSID", { wifi: [{ connected: true }] }, {}, "Wi-Fi"],
  ["active Wi-Fi with an empty SSID", { wifi: [{ connected: true, ssid: "" }] }, {}, "Wi-Fi"],
  ["modem fallback with no active Wi-Fi", { wifi: [{ connected: false }] },
    { technology: "LTE", state: "registered" }, "LTE · registered"],
  ["unavailable when neither connection is known", { wifi: [] }, {}, "확인할 수 없음"],
  ["modem fallback when the network request fails", null, { state: "registered" }, "registered"],
  ["unavailable when the network request fails and there is no modem", null, {}, "확인할 수 없음"],
  ["unavailable when the network response has no Wi-Fi array", {}, {}, "확인할 수 없음"],
];

for (const [description, network, connectivity, expected] of cases) {
  test(description, async () => {
    const fields = new Map();
    const requests = [];
    const refresh = runInNewContext(refreshSource + "\nrefreshNordicDevice();", {
      async getJson(url) {
        requests.push(url);
        if (url === "/api/tools/device_info") {
          return { info: { identity: { device_type: "mici" }, connectivity } };
        }
        if (url === "/api/device_network") {
          if (network === null) throw new Error("Network request failed");
          return { network };
        }
        assert.equal(url, "/api/road-viewer/status");
        return { state: "connected" };
      },
      getUIText: (key, fallback) => key === "hybrid_unknown" ? "확인할 수 없음" : fallback,
      setText: (id, value) => fields.set(id, value),
      window: { CarrotToolsRuntime: { refreshGitPullStatus: async () => {} } },
      bulkGet: async () => ({ GitBranch: "ccnc-hda1-rust", GitCommit: "fd73cfe7fbc7" }),
    });
    assert.equal(fields.get("deviceNetwork"), "Loading…");
    await refresh;
    assert.deepEqual(requests, ["/api/tools/device_info", "/api/device_network", "/api/road-viewer/status"]);
    assert.equal(fields.get("deviceNetwork"), expected);
    assert.equal(fields.get("deviceVersion"), "ccnc-hda1-rust · fd73cfe7");
    assert.equal(fields.get("deviceRvStatus"), "connected");
  });
}
