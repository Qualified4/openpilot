//! Linux rtnetlink IPv4 address events (ccnc-hda1 `cweb_push.NetlinkAddrMonitor`).
use std::{
    os::fd::{AsRawFd, FromRawFd, OwnedFd},
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant},
};

pub const RTMGRP_IPV4_IFADDR: u32 = 0x10;
pub const RTM_NEWADDR: u16 = 20;
pub const RTM_DELADDR: u16 = 21;
const NLMSG_HDR_SIZE: usize = 16;

/// True when the packet holds an RTM_NEWADDR or RTM_DELADDR message.
pub fn ipv4_event(data: &[u8]) -> bool {
    let mut offset = 0;
    let mut found = false;
    while offset + NLMSG_HDR_SIZE <= data.len() {
        let field = |at: usize, size: usize| &data[offset + at..offset + at + size];
        let length = u32::from_ne_bytes(field(0, 4).try_into().unwrap_or([0; 4])) as usize;
        let kind = u16::from_ne_bytes(field(4, 2).try_into().unwrap_or([0; 2]));
        if length < NLMSG_HDR_SIZE {
            break;
        }
        found |= matches!(kind, RTM_NEWADDR | RTM_DELADDR);
        offset += (length + 3) & !3;
    }
    found
}

pub struct Monitor(Option<OwnedFd>);

#[allow(unsafe_code)]
fn open() -> Option<OwnedFd> {
    // SAFETY: plain socket syscall; the descriptor is owned right below.
    let fd = unsafe {
        libc::socket(
            libc::AF_NETLINK,
            libc::SOCK_RAW | libc::SOCK_CLOEXEC | libc::SOCK_NONBLOCK,
            libc::NETLINK_ROUTE,
        )
    };
    if fd < 0 {
        return None;
    }
    // SAFETY: `fd` was just returned by socket and is closed exactly once.
    let socket = unsafe { OwnedFd::from_raw_fd(fd) };
    // SAFETY: sockaddr_nl is plain data; all-zero is a valid unbound address.
    let mut address: libc::sockaddr_nl = unsafe { std::mem::zeroed() };
    address.nl_family = libc::AF_NETLINK as libc::sa_family_t;
    address.nl_groups = RTMGRP_IPV4_IFADDR;
    // SAFETY: `address` lives across the call and the length matches its type.
    let bound = unsafe {
        libc::bind(
            socket.as_raw_fd(),
            std::ptr::from_ref(&address).cast(),
            std::mem::size_of::<libc::sockaddr_nl>() as libc::socklen_t,
        )
    };
    (bound == 0).then_some(socket)
}

#[allow(unsafe_code)]
fn readable(fd: &OwnedFd, timeout: Duration) -> bool {
    let mut poll = libc::pollfd {
        fd: fd.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    let millis = timeout.as_millis().min(i32::MAX as u128) as libc::c_int;
    // SAFETY: one live pollfd for the duration of the call.
    unsafe { libc::poll(&mut poll, 1, millis) > 0 && poll.revents & libc::POLLIN != 0 }
}

#[allow(unsafe_code)]
fn drain(fd: &OwnedFd) -> bool {
    let mut buffer = vec![0_u8; 65536];
    let mut changed = false;
    loop {
        // SAFETY: `buffer` is writable for its full length.
        let read = unsafe { libc::recv(fd.as_raw_fd(), buffer.as_mut_ptr().cast(), buffer.len(), 0) };
        if read <= 0 {
            break;
        }
        changed |= ipv4_event(&buffer[..read as usize]);
    }
    changed
}

impl Monitor {
    /// Falls back to plain polling when AF_NETLINK is unavailable.
    pub fn open() -> Self {
        Self(open())
    }
    pub fn available(&self) -> bool {
        self.0.is_some()
    }
    /// Waits up to `seconds`; `true` as soon as an IPv4 address event arrives.
    /// Wakes every 50 ms to honour `stop`.
    pub fn wait(&self, seconds: f64, stop: &AtomicBool) -> bool {
        let deadline = Instant::now() + Duration::from_secs_f64(seconds.max(0.));
        while !stop.load(Ordering::Relaxed) {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return false;
            }
            let slice = remaining.min(Duration::from_millis(50));
            match &self.0 {
                Some(fd) => {
                    if readable(fd, slice) && drain(fd) {
                        return true;
                    }
                }
                None => std::thread::sleep(slice),
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn message(kind: u16, length: u32) -> Vec<u8> {
        let mut bytes = length.to_ne_bytes().to_vec();
        bytes.extend(kind.to_ne_bytes());
        bytes.extend([0_u8; 10]);
        bytes.resize(length as usize, 0);
        bytes
    }

    #[test]
    fn parses_packets_like_python_parse_netlink_ipv4_event() {
        assert!(ipv4_event(&message(RTM_NEWADDR, 16)));
        assert!(ipv4_event(&message(RTM_DELADDR, 24)));
        assert!(!ipv4_event(&message(16, 16))); // RTM_NEWLINK
        // Second message after 4-byte alignment of a 18-byte first message.
        let mut packet = message(16, 18);
        packet.resize(20, 0);
        packet.extend(message(RTM_NEWADDR, 16));
        assert!(ipv4_event(&packet));
        assert!(!ipv4_event(&message(RTM_NEWADDR, 8)[..8]));
        assert!(!ipv4_event(&[]));
    }

    #[test]
    fn opens_on_linux_and_times_out_without_events() {
        let monitor = Monitor::open();
        let stop = AtomicBool::new(false);
        let started = Instant::now();
        let _ = monitor.wait(0.1, &stop);
        assert!(started.elapsed() < Duration::from_secs(2));
        stop.store(true, Ordering::Relaxed);
        assert!(!monitor.wait(10., &stop));
    }
}
