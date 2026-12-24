//! Original web_settings.py and web_capabilities.py policies and persistence.
mod capabilities;
mod catalog;
mod catalog_cache;
mod coercion;
mod layout;
mod schema;

use crate::{json_fields::set, Error, Value};
pub use capabilities::{capability_client_spec, is_known_capability, resolve_capabilities};
pub use catalog::Catalog;
pub use catalog_cache::{clear_catalog_cache, load_catalog};
pub use schema::{client_spec, defaults, defaults_for_capability};
use std::{
    fs,
    os::unix::fs::PermissionsExt,
    path::{Path, PathBuf},
    sync::{Mutex, MutexGuard, PoisonError},
};

#[derive(Clone, Debug)]
pub struct WebSettings {
    settings_path: PathBuf,
    catalog_path: PathBuf,
}

/// Every request builds its own `WebSettings`, so the lock that spans one
/// read-change-write lives beside the type, not in it.
static FILE: Mutex<()> = Mutex::new(());

fn lock_file() -> MutexGuard<'static, ()> {
    FILE.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Replaces `path` in one step, through a temporary file no other writer uses.
fn replace(path: &Path, write: impl FnOnce(&Path) -> Result<(), Error>) -> Result<(), Error> {
    let parent = path.parent().unwrap_or_else(|| Path::new(""));
    let temporary = tempfile::Builder::new()
        .prefix(".web_settings.")
        .suffix(".tmp")
        .permissions(fs::Permissions::from_mode(0o666))
        .tempfile_in(parent)?;
    write(temporary.path())?;
    temporary.as_file().sync_all()?;
    temporary.persist(path).map_err(|error| error.error)?;
    Ok(())
}

enum Stored {
    Missing,
    Broken(Vec<u8>),
    Fields(Value),
}

fn load(path: &Path) -> Result<Stored, Error> {
    let bytes = match fs::read(path) {
        Ok(bytes) => bytes,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(Stored::Missing),
        Err(error) => return Err(error.into()),
    };
    let fields = std::str::from_utf8(&bytes)
        .ok()
        .and_then(|text| Value::parse(text).ok())
        .filter(|value| matches!(value, Value::Object(_)));
    Ok(fields.map_or(Stored::Broken(bytes), Stored::Fields))
}

pub fn sanitize(raw: &Value, catalog: &Catalog) -> Result<Value, Error> {
    let mut settings = defaults();
    for field in schema::FIELDS {
        let value = if raw.has(field.key) {
            raw.get(field.key).clone()
        } else if field.key == "web_upload_url" && raw.has("toss_upload_url") {
            raw.get("toss_upload_url").clone()
        } else {
            field.default()
        };
        set(&mut settings, field.key, field.coerce(&value)?)?;
    }
    for orientation in ["horizontal", "vertical"] {
        let keys = [
            format!("carrot_navi_{orientation}_area_1"),
            format!("carrot_navi_{orientation}_area_2"),
        ];
        let areas =
            catalog.normalize_layout([settings.get(&keys[0]), settings.get(&keys[1])], "live")?;
        for (key, area) in keys.iter().zip(areas) {
            set(&mut settings, key, Value::text(&area))?;
        }
    }
    Ok(settings)
}

/// Drops this port's upload default from a file an earlier build wrote it to,
/// leaving every other key as it is, so carrot-wip uses its own default again.
pub fn forget_stored_upload_default(path: &Path) {
    let _guard = lock_file();
    let Ok(Stored::Fields(mut value)) = load(path) else {
        return;
    };
    let Value::Object(fields) = &mut value else {
        return;
    };
    let before = fields.len();
    fields.retain(|(name, value)| {
        !(name
            .iter()
            .copied()
            .eq("web_upload_url".chars().map(u32::from))
            && value.text_eq(openpilot_web_upload::DEFAULT_WEB_UPLOAD_URL))
    });
    if fields.len() == before {
        return;
    }
    let _ = replace(path, |file| crate::state_json::write_json(file, &value));
}

impl WebSettings {
    pub fn new(settings_path: &Path, catalog_path: &Path) -> Self {
        Self {
            settings_path: settings_path.into(),
            catalog_path: catalog_path.into(),
        }
    }
    pub fn catalog(&self) -> Catalog {
        load_catalog(&self.catalog_path)
    }
    pub fn client_spec(&self) -> Value {
        client_spec(&self.catalog())
    }

    pub fn read(&self) -> Result<Value, Error> {
        match load(&self.settings_path) {
            Ok(Stored::Fields(raw)) => self.complete(raw),
            Ok(Stored::Missing | Stored::Broken(_)) | Err(_) => Ok(defaults()),
        }
    }

    fn complete(&self, mut raw: Value) -> Result<Value, Error> {
        for orientation in ["horizontal", "vertical"] {
            for (suffix, value) in [
                ("mode", "split"),
                ("area_1", "vision"),
                ("area_2", "navigation"),
            ] {
                let key = format!("carrot_navi_{orientation}_{suffix}");
                if !raw.has(&key) {
                    set(&mut raw, &key, Value::text(value))?;
                }
            }
        }
        sanitize(&raw, &self.catalog())
    }

    pub fn write(&self, settings: &Value) -> Result<Value, Error> {
        let _guard = lock_file();
        self.write_locked(settings)
    }

    fn write_locked(&self, settings: &Value) -> Result<Value, Error> {
        let clean = sanitize(settings, &self.catalog())?;
        let parent = self.settings_path.parent().unwrap_or_else(|| Path::new(""));
        fs::create_dir_all(parent)?;
        // carrot-wip reads this file too and takes a stored web_upload_url
        // over its own default. Writing this port's default made a device
        // switched back to carrot-wip keep uploading to this port's server;
        // left out, each branch falls back to its own default.
        let mut stored = clean.clone();
        if let Value::Object(fields) = &mut stored {
            fields.retain(|(name, value)| {
                !(name
                    .iter()
                    .copied()
                    .eq("web_upload_url".chars().map(u32::from))
                    && value.text_eq(openpilot_web_upload::DEFAULT_WEB_UPLOAD_URL))
            });
        }
        replace(&self.settings_path, |file| {
            crate::state_json::write_json(file, &stored)
        })?;
        Ok(clean)
    }

    pub fn update(&self, updates: &Value) -> Result<Value, Error> {
        let _guard = lock_file();
        // A file that exists but cannot be read may still hold good values, so
        // that error stops the update. A broken one is kept once, then replaced.
        let mut current = match load(&self.settings_path)? {
            Stored::Fields(raw) => self.complete(raw)?,
            Stored::Missing => defaults(),
            Stored::Broken(bytes) => {
                let mut kept = self.settings_path.as_os_str().to_os_string();
                kept.push(".broken");
                replace(Path::new(&kept), |file| Ok(fs::write(file, &bytes)?))?;
                defaults()
            }
        };
        if updates.truth() && !matches!(updates, Value::Object(_)) {
            return Err(Error::Source(format!(
                "'{}' object has no attribute 'items'",
                updates.type_name()
            )));
        }
        if let Value::Object(fields) = updates {
            for (key, value) in fields {
                if let Some(field) = schema::FIELDS
                    .iter()
                    .find(|field| key.iter().copied().eq(field.key.chars().map(u32::from)))
                {
                    set(&mut current, field.key, value.clone())?;
                }
            }
        }
        self.write_locked(&current)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn start_page_defaults_to_home_and_restores_supported_tabs() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("web_settings.json");
        let settings = WebSettings::new(&path, &root.path().join("catalog.json"));
        assert!(settings.read().unwrap().get("start_page").text_eq("home"));
        for page in ["last", "carrot", "setting", "logs", "tools", "home"] {
            let update = Value::object([("start_page", Value::text(page))]);
            settings.update(&update).unwrap();
            assert!(settings.read().unwrap().get("start_page").text_eq(page));
        }
        for (old, expected) in [("terminal", "tools"), ("unknown", "home")] {
            fs::write(&path, format!(r#"{{"start_page":"{old}"}}"#)).unwrap();
            assert!(settings.read().unwrap().get("start_page").text_eq(expected));
        }
    }

    #[test]
    fn this_ports_upload_default_is_not_stored_for_carrot_wip_to_inherit() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("web_settings.json");
        let settings = WebSettings::new(&path, &root.path().join("catalog.json"));
        let written = settings
            .update(&Value::parse(r#"{"start_page":"tools"}"#).unwrap())
            .unwrap();
        // The caller and later reads still see this port's default.
        assert!(written
            .get("web_upload_url")
            .text_eq(openpilot_web_upload::DEFAULT_WEB_UPLOAD_URL));
        let stored = fs::read_to_string(&path).unwrap();
        assert!(!stored.contains("web_upload_url"), "{stored}");
        assert!(settings
            .read()
            .unwrap()
            .get("web_upload_url")
            .text_eq(openpilot_web_upload::DEFAULT_WEB_UPLOAD_URL));
        // A saved original-project address reads as this port's default and is dropped.
        fs::write(
            &path,
            r#"{"web_upload_url":"https://upload.shind0.synology.me"}"#,
        )
        .unwrap();
        settings
            .update(&Value::parse(r#"{"start_page":"tools"}"#).unwrap())
            .unwrap();
        assert!(!fs::read_to_string(&path)
            .unwrap()
            .contains("web_upload_url"));
        // A file an earlier build wrote keeps its other keys.
        fs::write(
            &path,
            format!(
                r#"{{"carrot_only":1,"web_upload_url":"{}"}}"#,
                openpilot_web_upload::DEFAULT_WEB_UPLOAD_URL
            ),
        )
        .unwrap();
        forget_stored_upload_default(&path);
        let left = fs::read_to_string(&path).unwrap();
        assert!(
            left.contains("carrot_only") && !left.contains("web_upload_url"),
            "{left}"
        );
        // A server the user chose is kept.
        settings
            .update(&Value::parse(r#"{"web_upload_url":"https://example.com"}"#).unwrap())
            .unwrap();
        assert!(fs::read_to_string(&path)
            .unwrap()
            .contains("https://example.com"));
    }

    #[test]
    fn concurrent_updates_keep_every_change() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("web_settings.json");
        let settings = WebSettings::new(&path, &root.path().join("catalog.json"));
        for round in 0..100 {
            let page = if round % 2 == 0 { "tools" } else { "logs" };
            let url = format!("https://example.com/{round}");
            let updates = [
                Value::object([("start_page", Value::text(page))]),
                Value::object([("web_upload_url", Value::text(&url))]),
            ];
            std::thread::scope(|scope| {
                for update in &updates {
                    scope.spawn(|| settings.update(update).unwrap());
                }
            });
            let stored = settings.read().unwrap();
            assert!(stored.get("start_page").text_eq(page));
            assert!(stored.get("web_upload_url").text_eq(&url));
        }
        assert_eq!(fs::read_dir(root.path()).unwrap().count(), 1);
    }

    #[test]
    fn a_broken_file_is_kept_once_before_it_is_replaced() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("web_settings.json");
        let settings = WebSettings::new(&path, &root.path().join("catalog.json"));
        for broken in [
            &br#"{"web_upload_url":"https://example.com","#[..],
            &b"\xff\xfe"[..],
        ] {
            fs::write(&path, broken).unwrap();
            assert!(settings.read().unwrap().get("start_page").text_eq("home"));
            assert_eq!(fs::read(&path).unwrap(), broken);
            settings
                .update(&Value::object([("start_page", Value::text("tools"))]))
                .unwrap();
            assert!(settings.read().unwrap().get("start_page").text_eq("tools"));
            let kept: Vec<_> = fs::read_dir(root.path())
                .unwrap()
                .map(|entry| entry.unwrap().path())
                .filter(|entry| *entry != path)
                .collect();
            assert_eq!(kept.len(), 1, "{kept:?}");
            assert_eq!(fs::read(&kept[0]).unwrap(), broken);
        }
    }

    #[test]
    fn a_file_that_cannot_be_read_is_not_replaced_by_defaults() {
        use std::os::unix::fs::PermissionsExt;
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("web_settings.json");
        let settings = WebSettings::new(&path, &root.path().join("catalog.json"));
        let good = r#"{"web_upload_url":"https://example.com"}"#;
        fs::write(&path, good).unwrap();
        fs::set_permissions(&path, fs::Permissions::from_mode(0o000)).unwrap();
        let update = Value::object([("start_page", Value::text("tools"))]);
        assert!(settings.update(&update).is_err());
        fs::set_permissions(&path, fs::Permissions::from_mode(0o600)).unwrap();
        assert_eq!(fs::read_to_string(&path).unwrap(), good);
    }
}
