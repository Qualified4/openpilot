use crate::{Commands, Error};
use openpilot_logging::{
    log_site,
    producer::Logger,
    record::{Level, Record},
};
use openpilot_params::Params;
use std::{
    collections::HashMap,
    ffi::OsString,
    io::Read,
    path::{Path, PathBuf},
    sync::atomic::{AtomicBool, Ordering},
    time::Duration,
};

#[derive(Clone)]
pub struct Paths {
    pub localtime: PathBuf,
    pub zoneinfo: PathBuf,
    pub systemd: PathBuf,
}
impl Default for Paths {
    fn default() -> Self {
        Self {
            localtime: "/data/etc/localtime".into(),
            zoneinfo: "/usr/share/zoneinfo".into(),
            systemd: "/lib/systemd/systemd".into(),
        }
    }
}
pub struct Services<'a> {
    pub params: &'a Params,
    pub logger: &'a mut Logger,
    pub commands: &'a mut dyn Commands,
    pub paths: &'a Paths,
}
pub fn priority(source: &str) -> u8 {
    match source {
        "app" => 3,
        "wifi" => 2,
        "gps" => 1,
        _ => 0,
    }
}
pub fn current(services: &mut Services<'_>) -> Result<String, Error> {
    Ok(
        openpilot_params_typed::get_string(services.params, "TimezoneSource", services.logger)?
            .unwrap_or_default(),
    )
}
pub fn apply(zone: &str, source: &str, services: &mut Services<'_>) -> Result<bool, Error> {
    let target = services.paths.zoneinfo.join(zone);
    if zone.is_empty() || !target.is_file() {
        services.logger.emit(
            log_site!(),
            Record::text(
                Level::Error,
                format!("timezone: invalid zone '{zone}' (source={source})"),
            ),
        )?;
        return Ok(false);
    }
    if priority(source) < priority(&current(services)?) {
        return Ok(false);
    }
    let target = target.canonicalize()?;
    if !target.starts_with(services.paths.zoneinfo.canonicalize()?) || !install(&target, services)?
    {
        return Ok(false);
    }
    services.params.put("TimezoneName", zone.as_bytes())?;
    services.params.put("TimezoneSource", source.as_bytes())?;
    services.logger.emit(
        log_site!(),
        Record::text(
            Level::Info,
            format!("timezone: set to {zone} (source={source})"),
        ),
    )?;
    Ok(true)
}
// Wi-Fi and app settings suppress further lookups. Preserve the selected zone
// and its source while migrating old links before the first runtime cycle.
pub(crate) fn migrate_link(services: &mut Services<'_>) -> Result<(), Error> {
    let localtime = &services.paths.localtime;
    if localtime.is_symlink() && localtime.is_file() {
        let target = localtime.canonicalize()?;
        if target.starts_with(services.paths.zoneinfo.canonicalize()?) {
            install(&target, services)?;
        }
    }
    Ok(())
}

fn install(target: &Path, services: &mut Services<'_>) -> Result<bool, Error> {
    let localtime = &services.paths.localtime;
    if localtime.symlink_metadata().is_ok_and(|m| m.is_file())
        && std::fs::read(localtime)? == std::fs::read(target)?
    {
        return Ok(true);
    }
    std::fs::create_dir_all(
        localtime
            .parent()
            .ok_or(Error::Contract("localtime has no parent"))?,
    )?;
    // AGNOS touches localtime at boot. Replace the link itself atomically
    // so touch never follows it onto the read-only zoneinfo filesystem.
    let staged = localtime.with_extension("timed.tmp");
    for args in [
        vec![
            OsString::from("cp"),
            "--remove-destination".into(),
            "-T".into(),
            target.as_os_str().to_owned(),
            staged.as_os_str().to_owned(),
        ],
        vec![
            OsString::from("mv"),
            "-fT".into(),
            staged.into_os_string(),
            localtime.as_os_str().to_owned(),
        ],
    ] {
        let status = services.commands.run(&args)?;
        if !status.success() {
            crate::exception(
                services.logger,
                "timezone: failed to set /data/etc/localtime",
                &args,
                status,
            )?;
            return Ok(false);
        }
    }
    Ok(true)
}

pub fn from_gps(longitude: f64) -> Result<String, Error> {
    if !longitude.is_finite() {
        return Err(Error::Contract("nonfinite longitude"));
    }
    let offset = (longitude / 15.0).round_ties_even().clamp(-12.0, 14.0);
    Ok(if offset == 0.0 {
        "Etc/GMT".into()
    } else {
        format!(
            "Etc/GMT{}{:.0}",
            if offset > 0.0 { "-" } else { "+" },
            offset.abs()
        )
    })
}
#[derive(Clone)]
pub struct Internet {
    pub endpoint: String,
    pub timeout: Duration,
}
impl Default for Internet {
    fn default() -> Self {
        Self {
            endpoint: "http://ip-api.com/json/?fields=status,timezone".into(),
            timeout: Duration::from_secs(5),
        }
    }
}
impl Internet {
    pub fn lookup_until_stopped(&self, paths: &Paths, stop: &AtomicBool) -> Option<String> {
        let internet = self.clone();
        let paths = paths.clone();
        let worker = std::thread::Builder::new()
            .name("timed-geolocation".into())
            .spawn(move || internet.lookup(&paths))
            .ok()?;
        while !worker.is_finished() {
            if stop.load(Ordering::Relaxed) {
                // Only runtime shutdown sets this flag. The caller exits without
                // applying a result; process exit closes this worker's sockets.
                // Normal lookups always join, retaining per-I/O timeout semantics.
                return None;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        worker.join().ok().flatten()
    }
    pub fn lookup(&self, paths: &Paths) -> Option<String> {
        // The source intentionally suppresses every HTTP/JSON/zone validation failure.
        let config = ureq::Agent::config_builder()
            .timeout_connect(Some(self.timeout))
            .timeout_global(None)
            .max_idle_connections(0)
            .max_redirects(0)
            .user_agent("openpilot-timed")
            .build();
        let agent = openpilot_http_transport::socket_timeout_agent(config, self.timeout);
        let mut endpoint = url::Url::parse(&self.endpoint).ok()?;
        let mut redirects = HashMap::<String, usize>::new();
        let mut response = loop {
            let mut response = agent
                .get(endpoint.as_str())
                .header("accept-encoding", "identity")
                .call()
                .ok()?;
            if !matches!(response.status().as_u16(), 301 | 302 | 303 | 307 | 308) {
                if !response.status().is_success() {
                    return None;
                }
                break response;
            }
            let location = response
                .headers()
                .get("location")
                .or_else(|| response.headers().get("uri"))?
                .to_str()
                .ok()?;
            endpoint = endpoint.join(location).ok()?;
            let previous = redirects.get(endpoint.as_str()).copied().unwrap_or(0);
            // urllib limits repeated destinations independently of distinct URLs.
            if previous >= 4 || redirects.len() >= 10 {
                return None;
            }
            redirects.insert(endpoint.as_str().to_owned(), previous + 1);
            std::io::copy(&mut response.body_mut().as_reader(), &mut std::io::sink()).ok()?;
        };
        let mut body = Vec::new();
        response
            .body_mut()
            .as_reader()
            .read_to_end(&mut body)
            .ok()?;
        let [status, zone] = openpilot_logmessaged::string_fields(
            std::str::from_utf8(&body).ok()?,
            ["status", "timezone"],
        )
        .ok()?;
        let zone = zone?;
        (status.as_deref() == Some("success")
            && !zone.is_empty()
            && paths.zoneinfo.join(&zone).is_file())
        .then_some(zone)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_logging::producer::Factory;
    use std::{
        fs,
        os::unix::fs::symlink,
        process::{Command, ExitStatus},
    };

    #[derive(Default)]
    struct LocalCommands(usize);
    impl Commands for LocalCommands {
        fn run(&mut self, args: &[OsString]) -> std::io::Result<ExitStatus> {
            self.0 += 1;
            Command::new(&args[0]).args(&args[1..]).status()
        }
    }

    fn with_services(test: impl FnOnce(&mut Services<'_>)) -> usize {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        let mut logger = Factory::new(format!("ipc://{}/log", root.path().display()))
            .unwrap()
            .logger();
        let mut commands = LocalCommands::default();
        let paths = Paths {
            localtime: root.path().join("localtime"),
            zoneinfo: root.path().join("zoneinfo"),
            ..Paths::default()
        };
        fs::create_dir(&paths.zoneinfo).unwrap();
        fs::write(paths.zoneinfo.join("UTC"), b"utc").unwrap();
        fs::write(paths.zoneinfo.join("Seoul"), b"seoul").unwrap();
        test(&mut Services {
            params: &params,
            logger: &mut logger,
            commands: &mut commands,
            paths: &paths,
        });
        commands.0
    }

    #[test]
    fn replaces_matching_symlink_with_regular_file() {
        with_services(|s| {
            symlink(s.paths.zoneinfo.join("UTC"), &s.paths.localtime).unwrap();
            assert!(apply("UTC", "wifi", s).unwrap());
            assert!(s.paths.localtime.symlink_metadata().unwrap().is_file());
            assert_eq!(fs::read(&s.paths.localtime).unwrap(), b"utc");
        });
    }

    #[test]
    fn identical_file_skips_commands_but_updates_source() {
        let calls = with_services(|s| {
            fs::write(&s.paths.localtime, b"utc").unwrap();
            assert!(apply("UTC", "wifi", s).unwrap());
            assert_eq!(current(s).unwrap(), "wifi");
        });
        assert_eq!(calls, 0);
    }

    #[test]
    fn changes_file_only_for_allowed_source() {
        with_services(|s| {
            fs::write(&s.paths.localtime, b"utc").unwrap();
            assert!(apply("Seoul", "wifi", s).unwrap());
            assert!(!apply("UTC", "gps", s).unwrap());
            assert_eq!(fs::read(&s.paths.localtime).unwrap(), b"seoul");
        });
    }

    #[test]
    fn never_copies_files_outside_zoneinfo() {
        let calls = with_services(|s| {
            let other = s.paths.localtime.with_extension("other");
            fs::write(&other, b"unrelated").unwrap();
            symlink(&other, &s.paths.localtime).unwrap();
            migrate_link(s).unwrap();
            assert!(!apply("../localtime.other", "wifi", s).unwrap());
            assert!(s.paths.localtime.is_symlink());
        });
        assert_eq!(calls, 0);
    }

    #[test]
    fn startup_migrates_app_link_without_changing_source() {
        with_services(|s| {
            s.params.put("TimezoneSource", b"app").unwrap();
            symlink(s.paths.zoneinfo.join("Seoul"), &s.paths.localtime).unwrap();
            migrate_link(s).unwrap();
            assert!(s.paths.localtime.symlink_metadata().unwrap().is_file());
            assert_eq!(fs::read(&s.paths.localtime).unwrap(), b"seoul");
            assert_eq!(current(s).unwrap(), "app");
        });
    }
}
