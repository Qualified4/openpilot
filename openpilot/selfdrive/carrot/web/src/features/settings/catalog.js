export function normalizeSettingsCatalog(catalog) {
  if (!catalog || !Array.isArray(catalog.categories) || !catalog.categories.length) return catalog;

  const itemIndex = new Map();
  Object.values(catalog.items_by_group || {}).forEach((items) => {
    (items || []).forEach((item) => {
      if (item?.name) itemIndex.set(item.name, item);
    });
  });

  const groups = [];
  const itemsByGroup = {};
  catalog.categories.forEach((category) => {
    (category.groups || []).forEach((group) => {
      groups.push({
        group: group.id,
        ko: group.ko,
        en: group.en,
        zh: group.zh,
        count: group.count,
        category: category.id,
      });

      const items = [];
      (group.sections || []).forEach((section) => {
        const sectionLabel = {
          id: section.id,
          ko: section.ko,
          en: section.en,
          zh: section.zh,
        };
        (section.items || []).forEach((name) => {
          const item = itemIndex.get(name);
          if (item) items.push({ ...item, __section: sectionLabel });
        });
      });
      itemsByGroup[group.id] = items;
    });
  });

  catalog.groups = groups;
  catalog.items_by_group = itemsByGroup;
  return catalog;
}

function projectSettingsMenu(catalog, menu) {
  const items = new Map(Object.values(catalog.items_by_group || {})
    .flat().map((item) => [item.name, item]));

  const categories = menu.map(({ groups, ...category }) => ({
    ...category,
    menuCount: groups.reduce((sum, group) => sum + (group.groups || [group]).reduce((n, section) => n + section.params.length, 0), 0),
    groups: groups.flatMap(({ params, groups: subsections, ...group }) => {
      const sections = (subsections || [{ id: group.id, params }]).map(({ params, ...section }) => ({
        ...section,
        items: params.filter((name) => items.has(name)),
      })).filter((section) => section.items.length);
      const count = sections.flatMap((section) => section.items).filter((name) => {
        const item = items.get(name);
        return !item.detail_parent && !item.search_only;
      }).length;
      return sections.length ? [{ ...group, sections, count }] : [];
    }),
  })).filter((category) => category.groups.length);
  return normalizeSettingsCatalog({ ...catalog, categories });
}

export function createSettingsCatalogState(menu = null) {
  let currentCatalog = null;
  let currentSource = null;
  let currentSnapshot = null;

  function commit(catalog, snapshot = null) {
    if (!catalog || typeof catalog !== "object") throw new TypeError("Settings catalog must be an object");
    if ((currentSource === catalog || currentCatalog === catalog) && currentSnapshot === snapshot) {
      return { catalog: currentCatalog, changed: false };
    }

    currentSource = catalog;
    currentCatalog = menu ? projectSettingsMenu(catalog, menu) : normalizeSettingsCatalog(catalog);
    currentSnapshot = snapshot;
    return { catalog: currentCatalog, changed: true };
  }

  function peek() {
    return currentCatalog;
  }

  return Object.freeze({ commit, peek });
}
