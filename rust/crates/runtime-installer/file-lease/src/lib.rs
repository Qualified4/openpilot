//! Linux can certify that an updater-owned file has no other read/write
//! opens even when procfs hides another user's file descriptors.
use std::{fs::File, io, os::fd::AsRawFd};

fn fcntl(file: &File, command: libc::c_int, argument: libc::c_int) -> io::Result<libc::c_int> {
    // SAFETY: all three operations below take an integer (or no argument).
    // The borrowed File keeps the descriptor live for the entire call.
    let result = unsafe { libc::fcntl(file.as_raw_fd(), command, argument) };
    if result < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(result)
    }
}

pub struct WriteLease(File);

impl WriteLease {
    pub fn acquire(file: File) -> io::Result<Self> {
        // A competing open requests a break. SIGURG is ignored by default,
        // so the recovery process can check for that request before unlink.
        fcntl(&file, linux_raw_sys::general::F_SETSIG as _, libc::SIGURG)?;
        fcntl(&file, libc::F_SETLEASE, libc::F_WRLCK)?;
        Ok(Self(file))
    }

    pub fn exclusive(&self) -> io::Result<bool> {
        Ok(fcntl(&self.0, libc::F_GETLEASE, 0)? == libc::F_WRLCK)
    }
}
