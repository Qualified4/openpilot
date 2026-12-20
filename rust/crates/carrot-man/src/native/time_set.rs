use crate::Error;
use chrono::{Datelike, TimeZone, Utc};
use openpilot_params::Params;
use openpilot_runtime_core::localtime::{plan, Update};
use std::{path::Path, process::Command};

pub fn set_time(epoch: i64, timezone: &str, params: &Params) -> Result<(), Error> {
    apply(
        epoch,
        timezone,
        params,
        Path::new("/data/etc/localtime"),
        Utc::now().timestamp_millis(),
        |name, args| Ok(Command::new(name).args(args).status()?.success()),
    )
}
pub fn apply(
    epoch: i64,
    timezone: &str,
    params: &Params,
    localtime: &Path,
    now_millis: i64,
    mut run: impl FnMut(&str, &[String]) -> std::io::Result<bool>,
) -> Result<(), Error> {
    let new_time = Utc
        .timestamp_opt(epoch, 0)
        .single()
        .filter(|t| (1..=9999).contains(&t.year()))
        .ok_or(Error::Contract("epoch datetime range"))?;
    let no_timezone = localtime
        .metadata()
        .map_or(true, |metadata| metadata.len() == 0);
    let set_clock = now_millis.abs_diff(new_time.timestamp_millis()) >= 10_000 || no_timezone;
    if !set_clock && !localtime.is_symlink() {
        return Ok(());
    }
    let zoneinfo = Path::new("/usr/share/zoneinfo");
    let target = zoneinfo.join(timezone);
    let installed = match plan(zoneinfo, &target, localtime)? {
        Update::Invalid => false,
        Update::Unchanged => true,
        Update::Replace([copy, rename]) => run("sudo", &copy)? && run("sudo", &rename)?,
    };
    if installed {
        params.put("TimezoneName", timezone.as_bytes())?;
        params.put("TimezoneSource", b"app")?;
    }
    if !set_clock {
        return Ok(());
    }
    let _ = run(
        "sh",
        &[
            "-c".into(),
            format!("TZ=UTC date -s '{}'", new_time.format("%Y-%m-%d %H:%M:%S")),
        ],
    )?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{fs, os::unix::fs::symlink};

    #[test]
    fn migrates_link_without_setting_clock_and_skips_identical_copy() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        let localtime = root.path().join("localtime");
        let utc = Path::new("/usr/share/zoneinfo/UTC");
        symlink(utc, &localtime).unwrap();
        let mut commands = Vec::new();
        for (zone, now) in [("UTC", 0), ("UTC", 20_000), ("Asia/Seoul", 20_000)] {
            commands.clear();
            apply(0, zone, &params, &localtime, now, |name, args| {
                if name == "sh" {
                    commands.push("date".to_owned());
                    return Ok(true);
                }
                assert_eq!(name, "sudo");
                commands.push(args[0].clone());
                Ok(Command::new(&args[0]).args(&args[1..]).status()?.success())
            })
            .unwrap();
            assert!(localtime.symlink_metadata().unwrap().is_file());
            assert_eq!(
                fs::read(&localtime).unwrap(),
                fs::read(Path::new("/usr/share/zoneinfo").join(zone)).unwrap()
            );
            assert_eq!(
                params.get("TimezoneName").unwrap().unwrap(),
                zone.as_bytes()
            );
            assert_eq!(params.get("TimezoneSource").unwrap().unwrap(), b"app");
            match (zone, now) {
                (_, 0) => assert_eq!(commands, ["cp", "mv"]),
                ("UTC", _) => assert_eq!(commands, ["date"]),
                _ => assert_eq!(commands, ["cp", "mv", "date"]),
            }
        }
    }
}
