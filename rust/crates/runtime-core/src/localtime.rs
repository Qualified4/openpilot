//! AGNOS touches /data/etc/localtime at boot. A symlink into read-only
//! zoneinfo breaks boot.service, so install a complete file by rename.
use std::{
    fs, io,
    path::Path,
    sync::atomic::{AtomicU64, Ordering},
};

pub enum Update {
    Invalid,
    Unchanged,
    Replace([Vec<String>; 2]),
}

pub fn plan(zoneinfo: &Path, target: &Path, localtime: &Path) -> io::Result<Update> {
    if !target.is_file() {
        return Ok(Update::Invalid);
    }
    let target = target.canonicalize()?;
    if !target.starts_with(zoneinfo.canonicalize()?) {
        return Ok(Update::Invalid);
    }
    if localtime.symlink_metadata().is_ok_and(|m| m.is_file())
        && fs::read(localtime)? == fs::read(&target)?
    {
        return Ok(Update::Unchanged);
    }

    // All three daemons may update the same destination concurrently.
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let staged = localtime.with_extension(format!(
        "{}.{}.tmp",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    ));
    let path = |p: &Path| {
        p.to_str()
            .map(String::from)
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "invalid timezone path"))
    };
    Ok(Update::Replace([
        vec![
            "cp".into(),
            "--remove-destination".into(),
            "-T".into(),
            path(&target)?,
            path(&staged)?,
        ],
        vec!["mv".into(), "-fT".into(), path(&staged)?, path(localtime)?],
    ]))
}
