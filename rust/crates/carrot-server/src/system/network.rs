use super::wifi;
use crate::{params::Backend, Error, Value};
use std::{
    path::PathBuf,
    process::{Command, Stdio},
    sync::{Mutex, MutexGuard},
    time::Duration,
};

pub struct Network {
    pub program: PathBuf,
    cache: Mutex<Snapshot>,
    refresh_lock: Mutex<()>,
}

#[derive(Default)]
struct Snapshot {
    wifi: Vec<wifi::Entry>,
    active: Option<wifi::Entry>,
    address: String,
    ready: bool,
    scan_failed: bool,
}

impl Snapshot {
    fn networks(&self) -> Value {
        let mut rows = self.wifi.clone();
        if let Some(active) = &self.active {
            rows.retain(|row| row.ssid != active.ssid);
            for row in &mut rows {
                row.connected = false;
            }
            rows.insert(0, active.clone());
        }
        Value::Array(rows.into_iter().map(wifi::Entry::value).collect())
    }
}

impl Default for Network {
    fn default() -> Self {
        Self::new("nmcli".into())
    }
}

impl Network {
    pub fn new(program: PathBuf) -> Self {
        Self {
            program,
            cache: Mutex::default(),
            refresh_lock: Mutex::default(),
        }
    }

    fn output(&self, args: &[&str], seconds: u64) -> Option<String> {
        let captured = (|| {
            let mut child = Command::new(&self.program)
                // GLib replaces non-ASCII SSID characters with ? in the plain C locale.
                .env("LC_ALL", "C.UTF-8")
                .args(args)
                .stdout(Stdio::piped())
                .stderr(Stdio::piped())
                .spawn()?;
            openpilot_process_supervision::capture_output(&mut child, Duration::from_secs(seconds))
        })();
        match captured {
            Ok(output) if output.status.success() => Some(
                String::from_utf8_lossy(&output.stdout)
                    .replace("\r\n", "\n")
                    .replace('\r', "\n"),
            ),
            Ok(_) | Err(_) => None,
        }
    }

    fn cache(&self) -> Result<MutexGuard<'_, Snapshot>, Error> {
        self.cache
            .lock()
            .map_err(|_| Error::Source("network cache lock poisoned".into()))
    }

    pub fn snapshot(&self, params: &Backend) -> Result<Value, Error> {
        let (wifi, address, ready, scan_failed) = {
            let cache = self.cache()?;
            (
                cache.networks(),
                Value::text(&cache.address),
                cache.ready,
                cache.scan_failed,
            )
        };
        Ok(Value::object([
            ("wifi", wifi),
            ("ip_address", address),
            ("ready", Value::Bool(ready)),
            ("scan_failed", Value::Bool(scan_failed)),
            (
                "tethering_enabled",
                params.get("HotspotOnBoot", &Value::Bool(false)),
            ),
            (
                "roaming_enabled",
                params.get("GsmRoaming", &Value::Bool(false)),
            ),
            ("gsm_metered", params.get("GsmMetered", &Value::Bool(false))),
            ("apn", params.get("GsmApn", &Value::text(""))),
        ]))
    }

    #[cfg(test)]
    fn refresh(&self, params: &Backend) -> Result<Value, Error> {
        self.update()?;
        self.snapshot(params)
    }

    pub(super) fn update(&self) -> Result<(), Error> {
        // Serialize forced and background observations without blocking cache readers.
        let _refresh = self
            .refresh_lock
            .lock()
            .map_err(|_| Error::Source("network refresh lock poisoned".into()))?;
        let mut args = vec![
            "-t",
            "-f",
            "ACTIVE,SSID,SECURITY,SIGNAL",
            "dev",
            "wifi",
            "list",
        ];
        let list = args.len();
        args.extend(["ifname", "wlan0", "--rescan", "no"]);
        let cached = self.output(&args, 2);
        let active = cached.as_deref().and_then(|text| {
            wifi::networks(text)
                .into_iter()
                .find(|entry| entry.connected)
        });
        let has_active = active.is_some();
        if has_active {
            let mut cache = self.cache()?;
            cache.active = active;
            cache.ready = true;
            cache.scan_failed = false;
        }
        let scan = if direct_ap_active() {
            cached
        } else {
            args.truncate(list);
            args.extend(["--rescan", "auto"]);
            self.output(&args, 3)
        };
        let device = self.output(
            &[
                "-t",
                "-f",
                "GENERAL.STATE,IP4.ADDRESS",
                "dev",
                "show",
                "wlan0",
            ],
            2,
        );
        let mut cache = self.cache()?;
        let rows = wifi::networks(scan.as_deref().unwrap_or_default());
        let state = device
            .as_deref()
            .unwrap_or_default()
            .lines()
            .find_map(|line| line.strip_prefix("GENERAL.STATE:"))
            .and_then(|state| state.split_whitespace().next()?.parse::<u32>().ok());
        let disconnected = matches!(state, Some(10 | 20 | 30));
        let valid_empty = scan
            .as_deref()
            .is_some_and(|output| output.trim().is_empty())
            && disconnected;
        let list_available = !rows.is_empty() || valid_empty;
        cache.scan_failed = !has_active && !list_available;
        if list_available {
            if rows.iter().any(|row| row.connected) || !has_active {
                cache.active = None;
            }
            cache.wifi = rows;
            cache.ready = true;
        }
        if disconnected {
            cache.active = None;
            for row in &mut cache.wifi {
                row.connected = false;
            }
        }
        if let Some(device) = device {
            cache.address = wifi::address(
                device
                    .lines()
                    .find(|line| line.starts_with("IP4.ADDRESS"))
                    .unwrap_or_default(),
            );
        }
        Ok(())
    }
}

/// carrot's `common/wifi_coexistence.py`: jetlinkd's Wi-Fi direct helper is
/// serving a Jetson HUD from a private access point right now.
fn direct_ap_active() -> bool {
    let Some(value) = std::fs::read_to_string("/dev/shm/carrot-jetlink-direct-wifi.json")
        .ok()
        .and_then(|text| serde_json::from_str::<serde_json::Value>(&text).ok())
    else {
        return false;
    };
    let now = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    let now = now.tv_sec as f64 + now.tv_nsec as f64 * 1e-9;
    value["state"] == "active"
        && value["interface"] == "wljetson0"
        && value["updated"]
            .as_f64()
            .is_some_and(|updated| (0. ..8.).contains(&(now - updated)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{fs, os::unix::fs::PermissionsExt};

    #[test]
    fn probe_preserves_success_until_disconnect_is_confirmed() {
        let dir = tempfile::tempdir().unwrap();
        let script = dir.path().join("nmcli");
        fs::write(
            &script,
            r#"#!/bin/sh
cd "${0%/*}" || exit 1
[ "$LC_ALL" = C.UTF-8 ] || exit 1
case "$*" in
  *"show wlan0") cat device ;;
  *"--rescan no") cat active ;;
  *) cat scan ;;
esac
"#,
        )
        .unwrap();
        fs::set_permissions(&script, fs::Permissions::from_mode(0o700)).unwrap();
        let network = Network::new(script);
        let params = Backend::memory(dir.path().into());
        assert_eq!(
            network.snapshot(&params).unwrap().get("ready"),
            &Value::Bool(false)
        );
        let failed = network.refresh(&params).unwrap();
        assert!(!failed.get("ready").truth() && failed.get("scan_failed").truth());
        fs::write(dir.path().join("active"), "yes:현우의 Z Fold8:WPA2:15").unwrap();
        fs::write(dir.path().join("scan"), "no:other:WPA3:98").unwrap();
        fs::write(
            dir.path().join("device"),
            "GENERAL.STATE:100 (connected)\nIP4.ADDRESS[1]:192.0.2.5/24",
        )
        .unwrap();
        let good = network.refresh(&params).unwrap();
        assert!(good.get("ready").truth() && !good.get("scan_failed").truth());
        assert!(good.get("ip_address").text_eq("192.0.2.5"));
        let Value::Array(rows) = good.get("wifi") else {
            panic!()
        };
        assert_eq!(rows.len(), 2);
        assert!(rows[0].get("ssid").text_eq("현우의 Z Fold8") && rows[0].get("connected").truth());
        fs::remove_file(dir.path().join("scan")).unwrap();
        let active_only = network.refresh(&params).unwrap();
        assert!(active_only.get("ready").truth() && !active_only.get("scan_failed").truth());
        assert_eq!(active_only.get("wifi"), good.get("wifi"));
        fs::write(dir.path().join("active"), "").unwrap();
        for empty in [false, true] {
            if empty {
                fs::write(dir.path().join("scan"), "").unwrap();
            }
            let stale = network.refresh(&params).unwrap();
            assert_eq!(stale.get("wifi"), good.get("wifi"));
            assert!(stale.get("ready").truth() && stale.get("scan_failed").truth());
        }
        fs::write(dir.path().join("device"), "GENERAL.STATE:30 (disconnected)").unwrap();
        let empty = network.refresh(&params).unwrap();
        assert!(empty.get("ready").truth() && !empty.get("scan_failed").truth());
        assert_eq!(empty.get("wifi"), &Value::Array(vec![]));
    }
}
