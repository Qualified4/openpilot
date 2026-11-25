use crate::{
    json_fields::{array, field, fields, key, set},
    settings::Catalog,
    settings_menu::count_items,
    Error, Value,
};

impl Catalog {
    pub fn for_vehicle(&self, backend: &crate::params::Backend) -> Result<Self, Error> {
        let brand = backend.vehicle_brand();
        let ccnc = backend.ccnc_support();
        let mut hidden = Vec::new();
        for (_, items) in fields(&self.groups)? {
            for item in array(items)? {
                let name = item.get("name").string()?;
                if crate::params::ccnc_internal_setting(&name)
                    || (!ccnc.hda1 && item.get("requires_ccnc_hda1").truth())
                    || (!ccnc.camera_scc && item.get("requires_ccnc_camera_scc").truth())
                {
                    hidden.push(item.get("name").py_string()?);
                    continue;
                }
                if !brand.is_empty() && item.has("hidden_brands") {
                    for candidate in array(item.get("hidden_brands"))? {
                        if candidate.string()?.trim().to_lowercase() == brand {
                            hidden.push(item.get("name").py_string()?);
                            break;
                        }
                    }
                }
            }
        }
        // The Ray EV Comma Pedal keeps adjustable speed PID gains.
        if brand == "hyundai" && backend.ray_pedal_control() {
            hidden.retain(|name| {
                !["LongTuningKpV", "LongTuningKiV", "LongTuningKf"]
                    .iter()
                    .any(|gain| *name == Value::text(gain))
            });
        }
        if hidden.is_empty() {
            return Ok(self.clone());
        }
        let mut result = self.clone();
        if let Value::Object(groups) = &mut result.groups {
            for (_, items) in groups {
                *items = Value::Array(
                    array(items)?
                        .iter()
                        .filter(|item| !hidden.contains(item.get("name")))
                        .cloned()
                        .collect(),
                );
            }
        }
        let mut group_list = array(&result.groups_list)?.clone();
        for group in &mut group_list {
            let group_key = key(group.get("group"))?;
            let count = match field(fields(&result.groups)?, &group_key) {
                Some(items) => array(items)?
                    .iter()
                    .filter(|item| {
                        !item.get("detail_parent").truth() && !item.get("search_only").truth()
                    })
                    .count(),
                None => 0,
            };
            set(group, "count", Value::integer(count))?;
        }
        result.groups_list = Value::Array(group_list);
        if !matches!(result.categories, Value::Null) {
            let mut categories = array(&result.categories)?.clone();
            for category in &mut categories {
                let mut groups = array(category.get("groups"))?.clone();
                for group in &mut groups {
                    let mut section_list = array(group.get("sections"))?.clone();
                    for section in &mut section_list {
                        let items = array(section.get("items"))?
                            .iter()
                            .filter(|name| !hidden.contains(name))
                            .cloned()
                            .collect();
                        set(section, "items", Value::Array(items))?;
                    }
                    section_list.retain(|section| section.get("items").truth());
                    let count = count_items(&section_list, &result.by_name)?;
                    set(group, "sections", Value::Array(section_list))?;
                    set(group, "count", Value::integer(count))?;
                }
                groups.retain(|group| group.get("count").truth());
                set(category, "groups", Value::Array(groups))?;
            }
            result.categories = Value::Array(categories);
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::{Backend, CLUSTER_DISPLAY};
    use openpilot_params::{
        ccnc_display::{OPTION, PENDING, TRAFFIC},
        Params,
    };

    fn vehicle(brand: &str, flags: u32, ext: u32, long: bool) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<openpilot_cereal::car_capnp::car_params::Builder<'_>>();
        cp.set_brand(brand);
        cp.set_flags(flags);
        cp.set_ext_flags(ext);
        cp.set_openpilot_longitudinal_control(long);
        capnp::serialize::write_message_to_words(&message)
    }

    fn cc_visible(catalog: &Catalog, backend: &Backend) -> Vec<String> {
        fields(&catalog.for_vehicle(backend).unwrap().groups)
            .unwrap()
            .iter()
            .flat_map(|(_, items)| array(items).unwrap())
            .map(|item| item.get("name").string().unwrap())
            .filter(|name| name.starts_with("Ccnc"))
            .collect()
    }

    #[test]
    fn ccnc_catalog_uses_live_or_offroad_fingerprint_and_settings_keep_explicit_values() {
        let cat = Catalog::from_data(
            Value::parse(include_str!(
                "../../../../openpilot/selfdrive/carrot_settings.json"
            ))
            .unwrap(),
        )
        .unwrap();
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        let mut backend = Backend::native(params.clone(), root.path().join("state"));
        let hda1 = vehicle("hyundai", 0x2008, 1 << 20, true);
        let hda2 = vehicle("hyundai", 0x2009, 1 << 20, true);
        assert!(cc_visible(&cat, &backend).is_empty());
        assert!(backend.put(OPTION, &Value::Bool(true), None).is_err());

        params.put("CarParamsPersistent", &hda1).unwrap();
        assert_eq!(
            cc_visible(&cat, &backend),
            [CLUSTER_DISPLAY, OPTION, TRAFFIC]
        );
        let payload = cat
            .for_vehicle(&backend)
            .unwrap()
            .payload(root.path(), true);
        let items = array(payload.get("items_by_group").get("시작")).unwrap();
        assert!(items.iter().any(|item| item.get("name").text_eq(OPTION)
            && item.get("title").text_eq("CCNC 확장 표시 (HDA1)")));
        assert!(cat
            .by_name
            .get(OPTION)
            .get("etitle")
            .text_eq("CCNC extended display (HDA1)"));
        assert!(cat.by_name.get(TRAFFIC).get("ctitle").truth());
        backend.put(OPTION, &Value::Bool(true), None).unwrap();
        backend.put(TRAFFIC, &Value::Bool(false), None).unwrap();
        backend
            .put(CLUSTER_DISPLAY, &Value::integer(1), None)
            .unwrap();
        assert_ne!(
            backend.get(OPTION, &Value::Null),
            backend.get(TRAFFIC, &Value::Null)
        );

        params.put("CarParams", &hda2).unwrap();
        assert_eq!(cc_visible(&cat, &backend), [CLUSTER_DISPLAY, TRAFFIC]);
        assert!(backend.put(OPTION, &Value::Bool(true), None).is_err());
        assert!(params.get_bool(OPTION).unwrap());
        backend.put(OPTION, &Value::Bool(false), None).unwrap();
        assert!(!params.get_bool(OPTION).unwrap());

        for unsupported in [
            vehicle("toyota", 0x2008, 1 << 20, true),
            vehicle("hyundai", 0x2008, 1 << 20, false),
            b"broken".to_vec(),
        ] {
            params.put("CarParams", &unsupported).unwrap();
            assert!(cc_visible(&cat, &backend).is_empty());
            assert!(backend.put(OPTION, &Value::Bool(true), None).is_err());
        }

        params
            .clear(openpilot_params::CLEAR_ON_MANAGER_START)
            .unwrap();
        assert_eq!(
            cc_visible(&cat, &backend),
            [CLUSTER_DISPLAY, OPTION, TRAFFIC]
        );
        assert_eq!(params.get(TRAFFIC).unwrap().unwrap(), b"0");
        assert_eq!(params.get(CLUSTER_DISPLAY).unwrap().unwrap(), b"1");
        for key in [
            PENDING,
            "CcncMapProcess",
            "CcncVisionProcess",
            "CcncPosDisplayMode",
            "CcncStripNetRust",
            "CcncLaneColor",
        ] {
            assert!(!cat.by_name.has(key));
            assert!(backend.put(key, &Value::Bool(true), None).is_err());
        }
    }
}
