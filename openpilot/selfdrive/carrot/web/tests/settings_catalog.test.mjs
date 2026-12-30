import assert from "node:assert/strict";
import test from "node:test";
import catalogSource from "../../../carrot_settings.json" with { type: "json" };
import settingsMenu from "../src/features/settings/menu.json" with { type: "json" };
import { createSettingsDerivedModel, SETTING_DERIVED_IDS } from "../src/features/settings/derived_model.js";
import { createSettingsGroupRenderPlan, createSettingsItemLayoutPlan } from "../src/features/settings/dom_renderer.js";
import { filterSettingSearchEntries } from "../src/features/settings/search/entries.js";


import {
  createSettingsCatalogState,
  normalizeSettingsCatalog,
} from "../src/features/settings/catalog.js";

// Mirrors the payload shape built by server/services/settings.py:
// categories carry the 대>중>소 tree, items_by_group carries the definitions.
function createCatalog() {
  return {
    categories: [
      {
        id: "DRIVING",
        ko: "주행 설정",
        en: "Driving",
        groups: [
          {
            id: "SPEED",
            ko: "속도제어",
            en: "Speed",
            count: 2,
            sections: [
              { id: "SPEED_CAMERA", ko: "과속카메라", en: "Speed camera", items: ["AutoNaviSpeedCtrlEnd"] },
              { id: "SPEED_LIMIT", ko: "제한속도", en: "Speed limit", items: ["ApplyModelSpeed", "Unknown"] },
            ],
          },
        ],
      },
    ],
    items_by_group: {
      LEGACY: [
        { name: "AutoNaviSpeedCtrlEnd", min: 3, max: 20, default: 6 },
        { name: "ApplyModelSpeed", min: -120, max: 120, default: 0 },
      ],
    },
  };
}

test("a catalog without categories is returned untouched", () => {
  const flat = { groups: [{ group: "LEGACY" }], items_by_group: { LEGACY: [] } };
  assert.equal(normalizeSettingsCatalog(flat), flat);
  assert.equal(normalizeSettingsCatalog(null), null);
  assert.deepEqual(normalizeSettingsCatalog({ categories: [] }), { categories: [] });
});

test("categories are flattened into a group list that carries its category id", () => {
  const catalog = normalizeSettingsCatalog(createCatalog());
  assert.deepEqual(catalog.groups, [
    { group: "SPEED", ko: "속도제어", en: "Speed", zh: undefined, count: 2, category: "DRIVING" },
  ]);
});

test("section items are resolved from the definition index and tagged with __section", () => {
  const catalog = normalizeSettingsCatalog(createCatalog());
  const items = catalog.items_by_group.SPEED;

  assert.equal(items.length, 2, "an item with no definition must be dropped");
  assert.deepEqual(items.map((item) => item.name), ["AutoNaviSpeedCtrlEnd", "ApplyModelSpeed"]);
  assert.equal(items[0].__section.id, "SPEED_CAMERA");
  assert.equal(items[1].__section.ko, "제한속도");
  assert.equal(items[1].min, -120, "the original definition fields are preserved");
});

test("normalizing replaces the legacy flat grouping", () => {
  const catalog = normalizeSettingsCatalog(createCatalog());
  assert.equal(catalog.items_by_group.LEGACY, undefined);
});

test("normalizing preserves search-only items referenced by the menu", () => {
  const raw = createCatalog();
  raw.categories[0].groups[0].sections[0].items.push("DriverMonitoringEnabled");
  raw.items_by_group.LEGACY.push({
    name: "DriverMonitoringEnabled",
    default: 1,
    search_only: true,
  });

  const catalog = normalizeSettingsCatalog(raw);
  const item = catalog.items_by_group.SPEED.find((entry) => entry.name === "DriverMonitoringEnabled");
  assert.equal(item.search_only, true);
});

test("commit normalizes once and reports whether anything changed", () => {
  const state = createSettingsCatalogState();
  const raw = createCatalog();

  const first = state.commit(raw);
  assert.equal(first.changed, true);
  assert.equal(first.catalog.groups[0].group, "SPEED");
  assert.equal(state.peek(), first.catalog);

  const second = state.commit(first.catalog);
  assert.equal(second.changed, false, "the same catalog and snapshot must not re-normalize");
});

test("commit treats a new snapshot as a change even for the same catalog", () => {
  const state = createSettingsCatalogState();
  const catalog = normalizeSettingsCatalog(createCatalog());

  state.commit(catalog, { id: 1 });
  assert.equal(state.commit(catalog, { id: 2 }).changed, true);
});

test("commit rejects a non-object catalog", () => {
  const state = createSettingsCatalogState();
  assert.throws(() => state.commit(null), TypeError);
  assert.throws(() => state.commit("catalog"), TypeError);
  assert.equal(state.peek(), null);
});

test("presentation uses the full catalog without overwriting API definitions", () => {
  const source = { items_by_group: { original: catalogSource.params } };
  const { catalog } = createSettingsCatalogState(settingsMenu).commit(source);
  assert.equal(source.items_by_group.original.length, 169);
  const definitions = Object.values(catalog.items_by_group).flat()
    .map(({ __section, ...rest }) => rest);
  const byName = (items) => Object.fromEntries(items.map((item) => [item.name, item]));
  const hidden = ["PathOffset", "AdjustLaneOffset", "LatMpcPathCost", "LatMpcMotionCost",
    "LatMpcAccelCost", "LatMpcJerkCost", "LatMpcSteeringRateCost", "LatMpcInputOffset"];
  assert.deepEqual(byName(definitions), byName(catalogSource.params.filter(item => !hidden.includes(item.name))));
  const old = createSettingsDerivedModel({ catalog, favorites: hidden,
    profiles: [{ id: "old", values: Object.fromEntries(hidden.map(name => [name, 1])) }] });
  assert.deepEqual(old.getFavoriteEntries(), []);
  assert.ok(old.buildSearchEntries().every(({ name }) => !hidden.includes(name)));
  assert.deepEqual(catalog.categories.map(({ id }) => id), ["FOCUS", "GENERAL", "PROTECTED", "ADVANCED", "EXCLUDED"]);

  const model = createSettingsDerivedModel({
    catalog,
    favorites: ["AutoBlinkerControl", "AlwaysLateral"],
    profiles: [{ id: "saved", values: { AutoBlinkerControl: 1, AlwaysLateral: 1 } }],
  });
  assert.deepEqual(model.getItemEntriesForGroup("GENERAL_DISP_BRIGHT").map(({ item }) => item.name),
    ["ShowCustomBrightness", "OnroadAutoBrightnessMin", "ShowMiciFace"]);
  const [favoriteGroup, firstCategory] = model.getGroupsForDisplay();
  assert.equal(favoriteGroup.group, SETTING_DERIVED_IDS.favoritesGroup);
  assert.equal(firstCategory.category, "FOCUS");
  const vision = model.getItemEntriesForGroup("FOCUS_GAP").find(({ item }) => item.name === "LeadVisionDecel").item;
  assert.deepEqual([vision.control, vision.default, vision.min, vision.max], ["toggle", 0, 0, 1]);
  for (const field of ["title", "etitle", "ctitle", "descr", "edescr", "cdescr"]) {
    assert.ok(vision[field]?.trim(), field);
  }
  assert.equal(model.getGroupsForDisplay().some((entry) => entry.category === "EXCLUDED"), false);
  assert.equal(model.searchItemEntries("AutoBlinkerControl").entries.some(({ item }) => item.name === "AutoBlinkerControl"), false);
  const search = model.buildSearchEntries();
  const excluded = new Set(settingsMenu.at(-1).groups[0].params);
  assert.equal(excluded.size, 23);
  assert.ok(search.filter(({ source }) => source === "carrot").every(({ name }) => !excluded.has(name)));
  assert.equal(filterSettingSearchEntries(search, { query: "AutoBlinkerControl" }).some(({ name }) => name === "AutoBlinkerControl"), false);
  const scope = { type: "profile", profileId: "saved" };
  assert.deepEqual(filterSettingSearchEntries(search, { query: "AutoBlinkerControl", scope }).map(({ name }) => name), ["AutoBlinkerControl"]);
  assert.deepEqual(model.getFavoriteEntries().map(({ item }) => item.name), ["AlwaysLateral"]);
  assert.deepEqual(model.getValidFavoriteNames(), ["AutoBlinkerControl", "AlwaysLateral"]);
  assert.deepEqual(model.getItemEntriesForGroup("FOCUS_CCNC").slice(1, 4).map(({ item }) => item.name),
    ["CcncTrafficBackground", "CanfdBlinkerKick", "CanfdBlinkerKickModel"]);
  assert.deepEqual(model.getDetailEntries("FOCUS_STEER", "AutoTurnControl").map(({ item }) => item.name),
    ["AutoTurnControl", "AutoTurnControlRightLaneChange"]);
  assert.equal(model.getGroupMeta(model.findItemByName("CanfdBlinkerKickMode").group).category, "PROTECTED");
  const anchors = createSettingsItemLayoutPlan({ entries: model.getItemEntriesForGroup("SYS_NET"), group: "SYS_NET" });
  assert.equal(anchors.rows[0].section.key, "SYS_NET");

  const renderPlan = (advancedOpen) => createSettingsGroupRenderPlan({
    groups: model.getGroupsForDisplay(), ids: SETTING_DERIVED_IDS, advancedOpen,
  });
  const advanced = (plan) => plan.entries.filter((entry) => entry.group?.startsWith("HIDE_"));
  assert.ok(advanced(renderPlan(false)).length > 0);
  assert.ok(advanced(renderPlan(false)).every(({ hidden }) => hidden));
  assert.ok(advanced(renderPlan(true)).every(({ hidden }) => !hidden));

  const nonCcnc = { items_by_group: { original: catalogSource.params.filter(({ name }) => !name.startsWith("Ccnc")) } };
  const filtered = createSettingsCatalogState(settingsMenu).commit(nonCcnc).catalog;
  assert.equal(createSettingsDerivedModel({ catalog: filtered }).findItemByName("CcncExtendedDisplay"), null);
});
