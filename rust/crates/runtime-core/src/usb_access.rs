//! Grants the comma user access to the eGPU's USB device node.
//!
//! AGNOS ships no udev rule for the eGPU, so `/dev/bus/usb/BBB/DDD` stays
//! `root:root 0664` and libusb_open fails with `LIBUSB_ERROR_ACCESS`. AGNOS 20
//! has no udevd: its uevent helper makes USB nodes `root:root 0664` and the
//! comma user is in the root group, so such a node is already usable. Only
//! nodes whose sysfs device matches [`USB_IDS`] are touched; every failure is
//! reported and skipped so it can never stop boot or block a caller for long.
use rustix::{
    fs::{fstat, major, minor, openat, FileType, Mode, OFlags, Stat, CWD},
    process::{getegid, getgroups, Gid},
};
use std::{
    ffi::OsStr,
    fs,
    io::Write,
    os::{
        fd::{AsRawFd, OwnedFd},
        unix::fs::OpenOptionsExt,
    },
    path::{Path, PathBuf},
    process::{Child, Command, ExitStatus, Stdio},
    sync::atomic::{AtomicUsize, Ordering},
    thread,
    time::{Duration, Instant},
};

/// eGPU VID:PID pairs; must match `openpilot_usbgpu::hardware::USB_IDS`.
pub const USB_IDS: [(u16, u16); 2] = [(0xadd1, 0x0001), (0x3801, 0x0001)];

/// Linux `USB_DEVICE_MAJOR`: `/dev/bus/usb/BBB/DDD` nodes.
pub const USB_DEVICE_MAJOR: u32 = 189;

/// Outer bound on one `sudo` call: the inner `timeout -k 1 3` plus slack.
pub const SUDO_TIMEOUT: Duration = Duration::from_secs(5);

pub const RULES_PATH: &str = "etc/udev/rules.d/95-usbgpu.rules";
/// tmpfs fallback for AGNOS, whose `/etc` is on the read-only root; udev
/// reads `/run/udev/rules.d` too, and the rule is reinstalled every boot.
pub const RUNTIME_RULES_PATH: &str = "run/udev/rules.d/95-usbgpu.rules";
/// udev reads one file per name and `/etc` wins over `/run`, so when a
/// different `/etc` copy exists the `/run` rule takes a later name it cannot
/// shadow; being read later, its MODE assignment applies last.
pub const RUNTIME_OVERRIDE_RULES_PATH: &str = "run/udev/rules.d/96-usbgpu.rules";
pub const RULES: &str = "\
SUBSYSTEM==\"usb\", ATTR{idVendor}==\"3801\", ATTR{idProduct}==\"0001\", MODE=\"0666\"
SUBSYSTEM==\"usb\", ATTR{idVendor}==\"add1\", ATTR{idProduct}==\"0001\", MODE=\"0666\"
";

/// Runs one privileged command (`sudo -n <args>` in production) and says whether it succeeded.
pub type Privileged<'a> = &'a mut dyn FnMut(&[&OsStr]) -> bool;

/// Longest [`run_bounded`] waits for a killed child to exit before giving up on it.
pub const REAP_GRACE: Duration = Duration::from_millis(500);

/// Waits until `child` exits or `limit` passes; never blocks past `limit`.
fn wait_bounded(child: &mut Child, limit: Duration) -> Option<ExitStatus> {
    let deadline = Instant::now() + limit;
    loop {
        match child.try_wait() {
            Ok(Some(status)) => return Some(status),
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(10)),
            _ => return None,
        }
    }
}

/// Pause before the second grant pass so a re-enumerating eGPU settles.
pub const RETRY_DELAY: Duration = Duration::from_millis(150);

/// udevd's control socket. Absent on AGNOS 20, which removed udevd.
pub const UDEV_CONTROL_PATH: &str = "run/udev/control";

/// Whether this process can read and write a node: open to everyone, or
/// group read-write with a group this process has (`groups`).
fn usable(stat: &Stat, groups: &[Gid]) -> bool {
    let mode = stat.st_mode;
    mode & 0o666 == 0o666
        || (mode & 0o060 == 0o060 && groups.iter().any(|gid| gid.as_raw() == stat.st_gid))
}

/// The effective and supplementary groups of this process.
fn own_groups() -> Vec<Gid> {
    let mut groups = getgroups().unwrap_or_default();
    groups.push(getegid());
    groups
}

/// Runs `command` for at most `timeout`. A child still running then is sent
/// SIGKILL and given [`REAP_GRACE`] to exit; a privileged one the caller
/// cannot kill is abandoned rather than waited on forever.
pub fn run_bounded(mut command: Command, timeout: Duration) -> bool {
    let Ok(mut child) = command
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
    else {
        return false;
    };
    if let Some(status) = wait_bounded(&mut child, timeout) {
        return status.success();
    }
    let _ = child.kill();
    if wait_bounded(&mut child, REAP_GRACE).is_none() {
        eprintln!("eGPU USB access: abandoned unkillable child {}", child.id());
    }
    false
}

/// `sudo -n timeout -k 1 3 <args>`: never waits for a password, and the
/// privileged command itself is ended by root's `timeout` (TERM at 3 s, KILL
/// 1 s later), since the unprivileged caller cannot kill it.
pub fn sudo(args: &[&OsStr]) -> bool {
    let mut command = Command::new("sudo");
    command.args(["-n", "timeout", "-k", "1", "3"]).args(args);
    run_bounded(command, SUDO_TIMEOUT)
}

fn hex(path: &Path) -> Option<u16> {
    u16::from_str_radix(fs::read_to_string(path).ok()?.trim(), 16).ok()
}

fn decimal(path: &Path, max: u16) -> Option<u16> {
    let text = fs::read_to_string(path).ok()?;
    let text = text.trim();
    if text.is_empty() || !text.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    text.parse().ok().filter(|value| (1..=max).contains(value))
}

/// An enumerated eGPU: its USB bus and device numbers.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Address {
    pub bus: u16,
    pub device: u16,
}

impl Address {
    /// `dev/bus/usb/BBB/DDD`, relative to the system root.
    #[must_use]
    pub fn node(self) -> PathBuf {
        PathBuf::from(format!("dev/bus/usb/{:03}/{:03}", self.bus, self.device))
    }
    /// The kernel numbers usbfs nodes `(bus - 1) * 128 + (device - 1)` under major 189.
    #[must_use]
    pub fn matches(self, rdev_major: u32, rdev_minor: u32) -> bool {
        rdev_major == USB_DEVICE_MAJOR
            && u32::from(self.bus - 1) * 128 + u32::from(self.device - 1) == rdev_minor
    }
}

/// eGPUs currently enumerated under `root` (`/` on the device).
#[must_use]
pub fn addresses(root: &Path) -> Vec<Address> {
    let Ok(entries) = fs::read_dir(root.join("sys/bus/usb/devices")) else {
        return Vec::new();
    };
    let mut found = entries
        .flatten()
        .filter_map(|entry| {
            let device = entry.path();
            let id = (
                hex(&device.join("idVendor"))?,
                hex(&device.join("idProduct"))?,
            );
            if !USB_IDS.contains(&id) {
                return None;
            }
            Some(Address {
                bus: decimal(&device.join("busnum"), 999)?,
                device: decimal(&device.join("devnum"), 128)?,
            })
        })
        .collect::<Vec<_>>();
    found.sort();
    found.dedup();
    found
}

/// Opens `root/dev/bus/usb/BBB/DDD` one component at a time with
/// `O_NOFOLLOW`, so no symlink anywhere below `root` is followed, and keeps
/// the node only when it is the USB character device for `address`.
fn open_node(root: &Path, address: Address) -> Result<OwnedFd, String> {
    let node = address.node();
    let error = |what: &str| format!("{}: {what}", root.join(&node).display());
    let mut directory = openat(
        CWD,
        root,
        OFlags::PATH | OFlags::DIRECTORY | OFlags::CLOEXEC,
        Mode::empty(),
    )
    .map_err(|e| error(&e.to_string()))?;
    let components = node.iter().collect::<Vec<_>>();
    let (last, parents) = components.split_last().ok_or_else(|| error("empty"))?;
    for part in parents {
        directory = openat(
            &directory,
            *part,
            OFlags::PATH | OFlags::DIRECTORY | OFlags::NOFOLLOW | OFlags::CLOEXEC,
            Mode::empty(),
        )
        .map_err(|e| error(&format!("{}: {e}", Path::new(part).display())))?;
    }
    let fd = openat(
        &directory,
        *last,
        OFlags::PATH | OFlags::NOFOLLOW | OFlags::CLOEXEC,
        Mode::empty(),
    )
    .map_err(|e| error(&e.to_string()))?;
    let stat = fstat(&fd).map_err(|e| error(&e.to_string()))?;
    if FileType::from_raw_mode(stat.st_mode) != FileType::CharacterDevice {
        return Err(error("not a character device"));
    }
    if !address.matches(major(stat.st_rdev), minor(stat.st_rdev)) {
        return Err(error("not this eGPU's USB device"));
    }
    Ok(fd)
}

/// Only chmod a pinned inode. Re-open through the same no-follow walk to
/// verify what libusb will see, even if udev replaced the node during sudo.
fn grant_one(
    root: &Path,
    address: Address,
    run: Privileged<'_>,
    open: &impl Fn(&Path, Address) -> Result<OwnedFd, String>,
    groups: &[Gid],
) -> Result<bool, String> {
    let fd = open(root, address)?;
    let before = fstat(&fd).map_err(|e| e.to_string())?;
    if usable(&before, groups) {
        return Ok(false);
    }
    let pinned = format!("/proc/{}/fd/{}", std::process::id(), fd.as_raw_fd());
    let ok = run(&["chmod".as_ref(), "0666".as_ref(), pinned.as_ref()]);
    let current = open(root, address)?;
    let after = fstat(&current).map_err(|e| e.to_string())?;
    let same = (before.st_dev, before.st_ino) == (after.st_dev, after.st_ino);
    let mode = after.st_mode & 0o7777;
    if !same || !usable(&after, groups) {
        return Err(format!("chmod={ok} same_inode={same} mode={mode:04o}"));
    }
    Ok(true)
}

/// Return the number of verified changes. A failed pass gets one fresh
/// enumeration because a USB reset can change the address as well as the inode.
pub fn grant(root: &Path, run: Privileged<'_>) -> usize {
    grant_with(root, run, open_node, &own_groups())
}

fn grant_with(
    root: &Path,
    run: Privileged<'_>,
    open: impl Fn(&Path, Address) -> Result<OwnedFd, String>,
    groups: &[Gid],
) -> usize {
    let mut changed = 0;
    for pass in 1..=2 {
        if pass == 2 {
            thread::sleep(RETRY_DELAY);
        }
        let mut failed = false;
        let found = addresses(root);
        if pass == 2 && found.is_empty() {
            eprintln!("eGPU USB access: no device after rescan");
        }
        for address in found {
            let node = root.join(address.node());
            match grant_one(root, address, run, &open, groups) {
                Ok(applied) => {
                    changed += usize::from(applied);
                    if applied || pass == 2 {
                        eprintln!(
                            "eGPU USB access: {} verified usable pass={pass}",
                            node.display()
                        );
                    }
                }
                Err(error) => {
                    failed = true;
                    eprintln!(
                        "eGPU USB access: {} failed pass={pass}: {error}",
                        node.display()
                    );
                }
            }
        }
        if !failed {
            break;
        }
    }
    changed
}

/// A staged file created exclusively with mode 0600; removed on drop.
struct Staged(PathBuf);

impl Staged {
    fn create(contents: &str) -> std::io::Result<Self> {
        static NEXT: AtomicUsize = AtomicUsize::new(0);
        let mut last = None;
        for _ in 0..16 {
            let path = std::env::temp_dir().join(format!(
                "95-usbgpu.rules.{}.{}.{}",
                std::process::id(),
                NEXT.fetch_add(1, Ordering::Relaxed),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |elapsed| elapsed.subsec_nanos())
            ));
            match fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .mode(0o600)
                .open(&path)
            {
                Ok(mut file) => {
                    let staged = Self(path);
                    file.write_all(contents.as_bytes())?;
                    file.sync_all()?;
                    return Ok(staged);
                }
                Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => {
                    last = Some(error);
                }
                Err(error) => return Err(error),
            }
        }
        Err(last.unwrap_or_else(|| std::io::ErrorKind::AlreadyExists.into()))
    }
}

impl Drop for Staged {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

/// Installs [`RULES`] so a replugged or late eGPU is opened to everyone too.
/// `/etc` is tried first, then the `/run` tmpfs (AGNOS mounts `/etc` read-only,
/// so without the fallback udev resets the node to 0664 on every re-enumeration).
/// Nothing is written or reloaded when either copy already matches, or when
/// there is no udevd (AGNOS 20: its uevent helper handles hotplugged nodes and
/// `udevadm` is gone). Returns whether the rule is in place; failures are
/// reported, never fatal.
pub fn install_rules(root: &Path, run: Privileged<'_>) -> bool {
    if root.join(UDEV_CONTROL_PATH).symlink_metadata().is_err() {
        eprintln!("eGPU udev rule: no udevd; skipped (uevent helper owns hotplug)");
        return false;
    }
    let etc = root.join(RULES_PATH);
    let runtime = if etc.symlink_metadata().is_ok() {
        RUNTIME_OVERRIDE_RULES_PATH
    } else {
        RUNTIME_RULES_PATH
    };
    let targets = [etc, root.join(runtime)];
    if targets
        .iter()
        .any(|target| fs::read_to_string(target).is_ok_and(|text| text == RULES))
    {
        return true;
    }
    let staged = match Staged::create(RULES) {
        Ok(staged) => staged,
        Err(error) => {
            eprintln!("eGPU udev rule: staging failed: {error}");
            return false;
        }
    };
    let installed = targets.iter().find(|target| {
        let ok = run(&[
            "install".as_ref(),
            "-D".as_ref(),
            "-m".as_ref(),
            "0644".as_ref(),
            staged.0.as_os_str(),
            target.as_os_str(),
        ]);
        if !ok {
            eprintln!(
                "eGPU udev rule: cannot write {} (read-only?)",
                target.display()
            );
        }
        ok
    });
    drop(staged);
    let Some(installed) = installed else {
        eprintln!("eGPU udev rule: not installed; replugged eGPU stays 0664");
        return false;
    };
    if !run(&[
        "udevadm".as_ref(),
        "control".as_ref(),
        "--reload-rules".as_ref(),
    ]) {
        eprintln!("eGPU udev rule: reload failed");
    }
    for vendor in ["--attr-match=idVendor=3801", "--attr-match=idVendor=add1"] {
        let _ = run(&[
            "udevadm".as_ref(),
            "trigger".as_ref(),
            "--subsystem-match=usb".as_ref(),
            vendor.as_ref(),
            "--attr-match=idProduct=0001".as_ref(),
        ]);
    }
    let _ = run(&[
        "udevadm".as_ref(),
        "settle".as_ref(),
        "--timeout=2".as_ref(),
    ]);
    eprintln!("eGPU udev rule: installed {}", installed.display());
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        ffi::OsString,
        os::unix::fs::{MetadataExt, PermissionsExt},
    };

    fn device(root: &Path, name: &str, vendor: &str, product: &str, bus: &str, number: &str) {
        let path = root.join("sys/bus/usb/devices").join(name);
        fs::create_dir_all(&path).unwrap();
        for (file, value) in [
            ("idVendor", vendor),
            ("idProduct", product),
            ("busnum", bus),
            ("devnum", number),
        ] {
            fs::write(path.join(file), format!("{value}\n")).unwrap();
        }
    }

    fn at(bus: u16, device: u16) -> Address {
        Address { bus, device }
    }

    #[test]
    fn addresses_match_only_egpu_ids() {
        let root = tempfile::tempdir().unwrap();
        device(root.path(), "4-1", "3801", "0001", "4", "2");
        device(root.path(), "3-1", "add1", "0001", "3", "7");
        device(root.path(), "1-1", "bbaa", "ddcc", "1", "3"); // panda
        device(root.path(), "2-1", "3801", "0002", "2", "4"); // other product
        device(root.path(), "usb1", "1d6b", "0002", "1", "1"); // root hub
        assert_eq!(addresses(root.path()), vec![at(3, 7), at(4, 2)]);
        assert_eq!(at(4, 2).node(), Path::new("dev/bus/usb/004/002"));
    }

    #[test]
    fn addresses_refuse_path_escapes() {
        let root = tempfile::tempdir().unwrap();
        device(root.path(), "4-1", "3801", "0001", "../../etc", "2");
        device(root.path(), "4-2", "3801", "0001", "4", "/2");
        device(root.path(), "4-3", "3801", "0001", "0", "2");
        device(root.path(), "4-4", "3801", "0001", "4", "129");
        assert!(addresses(root.path()).is_empty());
    }

    #[test]
    fn rdev_must_be_this_usb_device() {
        // /dev/bus/usb/004/002 is 189:385 on the device.
        assert!(at(4, 2).matches(189, 385));
        assert!(at(1, 1).matches(189, 0));
        assert!(!at(4, 2).matches(189, 386)); // re-enumerated as another device
        assert!(!at(4, 2).matches(1, 385)); // not usbfs (e.g. /dev/null is 1:3)
    }

    fn grant_runs(root: &Path) -> (usize, usize) {
        let mut calls = 0;
        let changed = grant(root, &mut |_| {
            calls += 1;
            true
        });
        (changed, calls)
    }

    #[test]
    fn grant_refuses_symlinked_node_and_parent() {
        let root = tempfile::tempdir().unwrap();
        device(root.path(), "4-1", "3801", "0001", "4", "2");
        let bus = root.path().join("dev/bus/usb/004");
        fs::create_dir_all(&bus).unwrap();
        std::os::unix::fs::symlink("/dev/null", bus.join("002")).unwrap();
        assert_eq!(grant_runs(root.path()), (0, 0));

        // An intermediate directory that is a symlink is refused too.
        let other = tempfile::tempdir().unwrap();
        device(other.path(), "4-1", "3801", "0001", "4", "2");
        fs::create_dir_all(other.path().join("dev/bus")).unwrap();
        std::os::unix::fs::symlink(
            root.path().join("dev/bus/usb"),
            other.path().join("dev/bus/usb"),
        )
        .unwrap();
        fs::remove_file(bus.join("002")).unwrap();
        fs::write(bus.join("002"), "").unwrap();
        assert!(open_node(other.path(), at(4, 2))
            .unwrap_err()
            .contains("usb:"));
        assert_eq!(grant_runs(other.path()), (0, 0));
    }

    #[test]
    fn grant_refuses_regular_file_and_foreign_device() {
        let root = tempfile::tempdir().unwrap();
        device(root.path(), "4-1", "3801", "0001", "4", "2");
        let bus = root.path().join("dev/bus/usb/004");
        fs::create_dir_all(&bus).unwrap();
        fs::write(bus.join("002"), "").unwrap();
        fs::set_permissions(bus.join("002"), fs::Permissions::from_mode(0o644)).unwrap();
        assert!(open_node(root.path(), at(4, 2))
            .unwrap_err()
            .contains("character"));
        assert_eq!(grant_runs(root.path()), (0, 0));
    }

    fn test_node(root: &Path, address: Address) -> Result<OwnedFd, String> {
        openat(
            CWD,
            root.join(address.node()),
            OFlags::PATH | OFlags::NOFOLLOW,
            Mode::empty(),
        )
        .map_err(|e| e.to_string())
    }

    #[test]
    fn replaced_node_is_not_counted_and_retry_uses_new_address() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        device(root, "4-1", "3801", "0001", "4", "2");
        let node = root.join(at(4, 2).node());
        fs::create_dir_all(node.parent().unwrap()).unwrap();
        fs::write(&node, "").unwrap();
        fs::set_permissions(&node, fs::Permissions::from_mode(0o664)).unwrap();
        let next = root.join(at(4, 3).node());
        let mut calls = 0;
        let changed = grant_with(
            root,
            &mut |args| {
                calls += 1;
                assert!(Path::new(args[2]).starts_with("/proc"));
                fs::set_permissions(args[2], fs::Permissions::from_mode(0o666)).unwrap();
                if calls == 1 {
                    fs::remove_file(&node).unwrap();
                    fs::write(&node, "").unwrap();
                    fs::set_permissions(&node, fs::Permissions::from_mode(0o666)).unwrap();
                    device(root, "4-1", "3801", "0001", "4", "3");
                    fs::write(&next, "").unwrap();
                    fs::set_permissions(&next, fs::Permissions::from_mode(0o664)).unwrap();
                }
                true
            },
            test_node,
            &[],
        );
        assert_eq!((changed, calls), (1, 2));
        assert_eq!(
            fs::metadata(next).unwrap().permissions().mode() & 0o7777,
            0o666
        );
    }

    #[test]
    fn successful_command_with_wrong_mode_retries_only_once() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        device(root, "4-1", "3801", "0001", "4", "2");
        let node = root.join(at(4, 2).node());
        fs::create_dir_all(node.parent().unwrap()).unwrap();
        fs::write(&node, "").unwrap();
        fs::set_permissions(node, fs::Permissions::from_mode(0o664)).unwrap();
        let mut calls = 0;
        assert_eq!(
            grant_with(
                root,
                &mut |_| {
                    calls += 1;
                    true
                },
                test_node,
                &[],
            ),
            0
        );
        assert_eq!(calls, 2);
    }

    #[test]
    fn grant_failure_is_not_fatal() {
        let root = tempfile::tempdir().unwrap();
        device(root.path(), "4-1", "3801", "0001", "4", "2"); // node missing
        assert_eq!(grant(root.path(), &mut |_| false), 0);
        assert_eq!(grant(Path::new("/nonexistent-root"), &mut |_| true), 0);
    }

    #[test]
    fn hung_command_is_killed_at_the_timeout() {
        let started = Instant::now();
        let mut command = Command::new("sleep");
        command.arg("30");
        assert!(!run_bounded(command, Duration::from_millis(200)));
        assert!(started.elapsed() < Duration::from_secs(2));
        assert!(run_bounded(Command::new("true"), SUDO_TIMEOUT));
        assert!(!run_bounded(Command::new("false"), SUDO_TIMEOUT));
        assert!(!run_bounded(
            Command::new("/nonexistent/command"),
            SUDO_TIMEOUT
        ));
    }

    #[test]
    fn unkillable_child_is_abandoned_not_waited_on() {
        // Stands in for a root child the caller's SIGKILL cannot reach.
        let mut child = Command::new("sleep").arg("30").spawn().unwrap();
        let started = Instant::now();
        assert!(wait_bounded(&mut child, REAP_GRACE).is_none());
        let waited = started.elapsed();
        assert!(
            waited >= REAP_GRACE && waited < Duration::from_secs(2),
            "{waited:?}"
        );
        child.kill().unwrap();
        child.wait().unwrap();
    }

    fn args(args: &[&OsStr]) -> Vec<OsString> {
        args.iter().map(|arg| (*arg).to_owned()).collect()
    }

    /// Simulates `install -D -m 0644 <staged> <target>`, failing for `refuse`.
    fn fake_install(args: &[&OsStr], refuse: Option<&Path>) -> bool {
        assert_eq!(args[..4], ["install", "-D", "-m", "0644"]);
        let (staged, target) = (Path::new(args[4]), Path::new(args[5]));
        assert_eq!(fs::read_to_string(staged).unwrap(), RULES);
        let metadata = fs::symlink_metadata(staged).unwrap();
        assert!(metadata.is_file());
        assert_eq!(metadata.permissions().mode() & 0o777, 0o600);
        if refuse == Some(target) {
            return false;
        }
        fs::create_dir_all(target.parent().unwrap()).unwrap();
        fs::copy(staged, target).unwrap();
        true
    }

    fn expect_reload(calls: &[Vec<OsString>]) {
        assert_eq!(calls[0], ["udevadm", "control", "--reload-rules"]);
        for (call, vendor) in calls[1..3].iter().zip(["3801", "add1"]) {
            assert_eq!(
                *call,
                [
                    "udevadm",
                    "trigger",
                    "--subsystem-match=usb",
                    &format!("--attr-match=idVendor={vendor}"),
                    "--attr-match=idProduct=0001"
                ]
            );
        }
        assert_eq!(calls[3], ["udevadm", "settle", "--timeout=2"]);
        assert_eq!(calls.len(), 4);
    }

    #[test]
    fn install_rules_stages_exclusively_and_is_idempotent() {
        let root = with_udevd();
        let mut calls: Vec<Vec<OsString>> = Vec::new();
        let mut staged_path = None;
        let target = root.path().join(RULES_PATH);
        assert!(install_rules(root.path(), &mut |a: &[&OsStr]| {
            if a[0] == "install" {
                assert_eq!(a[5], target.as_os_str());
                staged_path = Some(PathBuf::from(a[4]));
                return fake_install(a, None);
            }
            calls.push(args(a));
            true
        }));
        assert!(!staged_path.unwrap().exists());
        assert_eq!(fs::read_to_string(&target).unwrap(), RULES);
        assert!(!root.path().join(RUNTIME_RULES_PATH).exists());
        expect_reload(&calls);
        calls.clear();
        assert!(install_rules(root.path(), &mut |a: &[&OsStr]| {
            calls.push(args(a));
            true
        }));
        assert!(calls.is_empty());
    }

    #[test]
    fn read_only_etc_falls_back_to_run_and_then_skips() {
        let root = with_udevd();
        let etc = root.path().join(RULES_PATH);
        let runtime = root.path().join(RUNTIME_RULES_PATH);
        let mut installs = Vec::new();
        let mut calls: Vec<Vec<OsString>> = Vec::new();
        assert!(install_rules(root.path(), &mut |a: &[&OsStr]| {
            if a[0] == "install" {
                installs.push(PathBuf::from(a[5]));
                return fake_install(a, Some(&etc));
            }
            calls.push(args(a));
            true
        }));
        assert_eq!(installs, [etc.clone(), runtime.clone()]);
        assert!(!etc.exists());
        assert_eq!(fs::read_to_string(&runtime).unwrap(), RULES);
        expect_reload(&calls);

        // Next boot: the /run copy already matches; nothing is installed or reloaded.
        calls.clear();
        assert!(install_rules(root.path(), &mut |a: &[&OsStr]| {
            calls.push(args(a));
            true
        }));
        assert!(calls.is_empty());

        // A stale /run copy is rewritten.
        fs::write(&runtime, "old").unwrap();
        assert!(install_rules(root.path(), &mut |a: &[&OsStr]| {
            if a[0] == "install" {
                return fake_install(a, Some(&etc));
            }
            true
        }));
        assert_eq!(fs::read_to_string(&runtime).unwrap(), RULES);
    }

    #[test]
    fn install_rules_both_targets_unwritable_is_fail_open() {
        let root = with_udevd();
        let mut staged = Vec::new();
        let mut targets = Vec::new();
        assert!(!install_rules(root.path(), &mut |a: &[&OsStr]| {
            assert_eq!(
                a[0], "install",
                "no reload or trigger after failed installs"
            );
            assert_eq!(fs::read_to_string(a[4]).unwrap(), RULES);
            staged.push(PathBuf::from(a[4]));
            targets.push(PathBuf::from(a[5]));
            false
        }));
        assert_eq!(
            targets,
            [
                root.path().join(RULES_PATH),
                root.path().join(RUNTIME_RULES_PATH)
            ]
        );
        assert!(staged.iter().all(|path| !path.exists()));
        assert!(!root.path().join(RULES_PATH).exists());
        assert!(!root.path().join(RUNTIME_RULES_PATH).exists());
    }

    /// A root with udevd's control socket, as on AGNOS 19.
    fn with_udevd() -> tempfile::TempDir {
        let root = tempfile::tempdir().unwrap();
        let control = root.path().join(UDEV_CONTROL_PATH);
        fs::create_dir_all(control.parent().unwrap()).unwrap();
        fs::write(control, "").unwrap();
        root
    }

    #[test]
    fn without_udevd_no_rule_is_written_and_udevadm_never_runs() {
        let root = tempfile::tempdir().unwrap();
        let mut calls = 0;
        assert!(!install_rules(root.path(), &mut |_| {
            calls += 1;
            true
        }));
        assert_eq!(calls, 0);
        assert!(!root.path().join(RULES_PATH).exists());
        assert!(!root.path().join(RUNTIME_RULES_PATH).exists());
    }

    #[test]
    fn group_writable_node_in_own_group_is_not_chmodded() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        device(root, "4-1", "3801", "0001", "4", "2");
        let node = root.join(at(4, 2).node());
        fs::create_dir_all(node.parent().unwrap()).unwrap();
        fs::write(&node, "").unwrap();
        // AGNOS 20: uevent helper leaves root:root 0664; comma is in group root.
        fs::set_permissions(&node, fs::Permissions::from_mode(0o664)).unwrap();
        let gid = Gid::from_raw(fs::metadata(&node).unwrap().gid());
        let mut calls = 0;
        let changed = grant_with(
            root,
            &mut |_| {
                calls += 1;
                true
            },
            test_node,
            &[gid],
        );
        assert_eq!((changed, calls), (0, 0));
        // 0644 is not group-writable: still chmodded, then verified.
        fs::set_permissions(&node, fs::Permissions::from_mode(0o644)).unwrap();
        let changed = grant_with(
            root,
            &mut |args| {
                fs::set_permissions(args[2], fs::Permissions::from_mode(0o666)).unwrap();
                true
            },
            test_node,
            &[gid],
        );
        assert_eq!(changed, 1);
    }

    #[test]
    fn node_already_open_to_all_is_not_chmodded() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        device(root, "4-1", "3801", "0001", "4", "2");
        let node = root.join(at(4, 2).node());
        fs::create_dir_all(node.parent().unwrap()).unwrap();
        fs::write(&node, "").unwrap();
        for mode in [0o666, 0o777] {
            fs::set_permissions(&node, fs::Permissions::from_mode(mode)).unwrap();
            let mut calls = 0;
            let changed = grant_with(
                root,
                &mut |_| {
                    calls += 1;
                    true
                },
                test_node,
                &[],
            );
            assert_eq!((changed, calls), (0, 0), "mode {mode:o}");
        }
    }

    #[test]
    fn a_different_read_only_etc_rule_is_not_shadowing_the_run_rule() {
        let root = with_udevd();
        let etc = root.path().join(RULES_PATH);
        fs::create_dir_all(etc.parent().unwrap()).unwrap();
        fs::write(&etc, "SUBSYSTEM==\"usb\", MODE=\"0664\"\n").unwrap();
        let mut installs = Vec::new();
        assert!(install_rules(root.path(), &mut |a: &[&OsStr]| {
            if a[0] == "install" {
                installs.push(PathBuf::from(a[5]));
                return fake_install(a, Some(&etc));
            }
            true
        }));
        let override_rule = root.path().join(RUNTIME_OVERRIDE_RULES_PATH);
        assert_eq!(installs, [etc.clone(), override_rule.clone()]);
        assert_eq!(fs::read_to_string(&override_rule).unwrap(), RULES);
        assert!(!root.path().join(RUNTIME_RULES_PATH).exists());
        // Next boot: the unshadowed /run copy matches; nothing runs.
        let mut calls = 0;
        assert!(install_rules(root.path(), &mut |_| {
            calls += 1;
            true
        }));
        assert_eq!(calls, 0);
    }
}
