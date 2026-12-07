use crate::{config::Config, monotonic, Error};
use openpilot_process_supervision::{CapturedChild, CapturedCommand};
use std::{
    ffi::OsString,
    io::{Read, Seek},
    net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddrV4},
    path::Path,
    process::Stdio,
    time::{Duration, Instant},
};

const WLAN_INTERFACE: &str = "wlan0";
const RTF_UP: u32 = 0x0001;
const RTF_REJECT: u32 = 0x0200;

/// Tracks the last `resolvectl default-route ppp0` value applied for the active PPP session
/// so periodic checks are idempotent and only mutate/flush on real state transitions.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DnsRouteState {
    applied_default_route: Option<bool>,
    last_sync_secs: Option<f64>,
}

impl DnsRouteState {
    pub fn reset(&mut self) {
        self.applied_default_route = None;
        self.last_sync_secs = None;
    }

    pub fn applied(&self) -> Option<bool> {
        self.applied_default_route
    }

    pub fn record_applied(&mut self, default_route: bool, now_secs: f64) {
        self.applied_default_route = Some(default_route);
        self.last_sync_secs = Some(now_secs);
    }

    pub fn should_probe(&self, now_secs: f64, interval_secs: f64) -> bool {
        if self.applied_default_route.is_none() {
            return false;
        }
        let interval = if interval_secs.is_finite() {
            interval_secs.max(0.0)
        } else {
            0.0
        };
        match self.last_sync_secs {
            Some(last) => now_secs - last >= interval,
            None => true,
        }
    }

    pub fn plan_transition(&mut self, wlan_upstream_active: bool, now_secs: f64) -> Option<bool> {
        self.last_sync_secs = Some(now_secs);
        let desired = desired_ppp_default_route(wlan_upstream_active);
        if self.applied_default_route == Some(desired) {
            None
        } else {
            Some(desired)
        }
    }

    pub fn sync_with<FP, FA>(
        &mut self,
        now_secs: f64,
        interval_secs: f64,
        probe_wlan_upstream: FP,
        apply_ppp_default_route: FA,
    ) -> bool
    where
        FP: FnOnce() -> bool,
        FA: FnOnce(bool) -> bool,
    {
        if !self.should_probe(now_secs, interval_secs) {
            return false;
        }
        let wlan_active = probe_wlan_upstream();
        let Some(desired) = self.plan_transition(wlan_active, now_secs) else {
            return false;
        };
        if apply_ppp_default_route(desired) {
            self.record_applied(desired, now_secs);
            true
        } else {
            false
        }
    }
}

/// (a) Returns true when `/proc/net/route` contains an active IPv4 default route (`0.0.0.0/0`)
/// on `iface` in the main routing table.
pub fn has_ipv4_default_route(proc_net_route: &str, iface: &str) -> bool {
    proc_net_route.lines().skip(1).any(|line| {
        let mut fields = line.split_whitespace();
        let Some(dev) = fields.next() else {
            return false;
        };
        if dev != iface {
            return false;
        }
        let Some(dest) = fields.next() else {
            return false;
        };
        let _gateway = fields.next();
        let Some(flags) = fields.next() else {
            return false;
        };
        let Some(mask) = fields.nth(3) else {
            return false;
        };
        u32::from_str_radix(dest, 16) == Ok(0)
            && u32::from_str_radix(mask, 16) == Ok(0)
            && u32::from_str_radix(flags, 16)
                .is_ok_and(|f| (f & RTF_UP) != 0 && (f & RTF_REJECT) == 0)
    })
}

fn is_dns_server_token(token: &str) -> bool {
    let addr = token.split_once('#').map_or(token, |(addr, _)| addr);
    if let Some(rest) = addr.strip_prefix('[') {
        let Some((host, tail)) = rest.split_once(']') else {
            return false;
        };
        let host = match host.split_once('%') {
            Some((ip, scope)) if !scope.is_empty() => ip,
            Some(_) => return false,
            None => host,
        };
        let port_ok = tail.is_empty()
            || tail
                .strip_prefix(':')
                .is_some_and(|port| port.parse::<u16>().is_ok());
        return port_ok && host.parse::<Ipv6Addr>().is_ok();
    }
    if let Some((ip, scope)) = addr.split_once('%') {
        return !scope.is_empty() && ip.parse::<Ipv6Addr>().is_ok();
    }
    addr.parse::<IpAddr>().is_ok() || addr.parse::<SocketAddrV4>().is_ok()
}

fn resolvectl_link_value<'a>(output: &'a str, iface: &str) -> Option<&'a str> {
    let suffix = format!("({iface})");
    output.lines().find_map(|line| {
        let (lhs, rhs) = line.split_once(':')?;
        let lhs = lhs.trim();
        if lhs.starts_with("Link ") && lhs.ends_with(&suffix) {
            Some(rhs.trim())
        } else {
            None
        }
    })
}

/// (b) Returns true when `resolvectl dns <iface>` lists at least one DNS server IP address.
pub fn resolvectl_has_dns_servers(output: &str, iface: &str) -> bool {
    resolvectl_link_value(output, iface)
        .is_some_and(|servers| servers.split_whitespace().any(is_dns_server_token))
}

/// (c) Returns true when `resolvectl default-route <iface>` explicitly reports `yes`.
pub fn resolvectl_is_default_route(output: &str, iface: &str) -> bool {
    resolvectl_link_value(output, iface).is_some_and(|value| value.eq_ignore_ascii_case("yes"))
}

/// Evaluates all 3 `wlan0` upstream invariants with short-circuiting so `resolvectl` is not
/// invoked when `/proc/net/route` has no IPv4 default route on `wlan0`.
/// Any missing invariant or query error returns `false` (fail-safe -> `ppp0 default-route yes`).
pub fn evaluate_wlan_upstream<FR, FD, FDR>(
    read_proc_route: FR,
    query_dns: FD,
    query_default_route: FDR,
) -> bool
where
    FR: FnOnce() -> Option<String>,
    FD: FnOnce() -> Option<String>,
    FDR: FnOnce() -> Option<String>,
{
    let Some(route_table) = read_proc_route() else {
        return false;
    };
    if !has_ipv4_default_route(&route_table, WLAN_INTERFACE) {
        return false;
    }
    let Some(dns_out) = query_dns() else {
        return false;
    };
    if !resolvectl_has_dns_servers(&dns_out, WLAN_INTERFACE) {
        return false;
    }
    let Some(default_route_out) = query_default_route() else {
        return false;
    };
    resolvectl_is_default_route(&default_route_out, WLAN_INTERFACE)
}

/// Desired `resolvectl default-route ppp0` boolean (`false` => `"no"`, `true` => `"yes"`).
pub fn desired_ppp_default_route(wlan_upstream_active: bool) -> bool {
    !wlan_upstream_active
}

pub fn default_route_arg(enabled: bool) -> &'static str {
    if enabled {
        "yes"
    } else {
        "no"
    }
}

#[derive(Default)]
pub struct Session {
    process: Option<CapturedChild>,
    pub fails: u32,
    peer: String,
    dns_route: DnsRouteState,
}
impl Session {
    pub fn start(&mut self, config: &Config) -> Result<(), Error> {
        let mut argv: Vec<OsString> = vec![
            config.sudo.clone().into(),
            "pppd".into(),
            config.ppp_port.clone().into(),
        ];
        argv.extend([
            "460800", "noauth", "nodetach", "noipdefault", "usepeerdns", "nodefaultroute", "connect",
            "/usr/sbin/chat -v ABORT 'NO CARRIER' ABORT 'NO DIALTONE' ABORT 'BUSY' ABORT 'NO ANSWER' ABORT 'ERROR' TIMEOUT 5 '' AT OK ATD*99***1# CONNECT ''",
            "lcp-echo-interval", "30", "lcp-echo-failure", "4", "mtu", "1500", "mru", "1500", "novj", "novjccomp",
            "ipcp-accept-local", "ipcp-accept-remote", "nomagic", "user", "\"\"", "password", "\"\"",
        ].into_iter().map(OsString::from));
        self.process = Some(command(config, argv)?.spawn_discarded()?);
        self.peer.clear();
        self.dns_route.reset();
        Ok(())
    }
    pub fn kill(&mut self, config: &Config) -> Result<(), Error> {
        run(config, &["killall", "-9", "pppd"])?;
        // Reap the owned pppd/sudo child; never leave a zombie after reconnect.
        if let Some(child) = self.process.as_mut() {
            if child.process.try_wait()?.is_none() {
                child.process.kill()?;
            }
            child.process.wait()?;
        }
        self.peer.clear();
        self.dns_route.reset();
        Ok(())
    }
    pub fn has_exited(&mut self) -> Result<bool, Error> {
        match self.process.as_mut() {
            Some(child) => Ok(child.process.try_wait()?.is_some()),
            None => Ok(false),
        }
    }
    pub fn routes(&mut self, config: &Config, ip: &str, peer: &str) -> Result<bool, Error> {
        if peer.is_empty() || peer == self.peer {
            return Ok(false);
        }
        if ip.parse::<Ipv4Addr>().is_err() || peer.parse::<Ipv4Addr>().is_err() {
            self.kill(config)?;
            return Ok(false);
        }
        cleanup(config)?;
        for args in [
            vec![
                "ip", "route", "add", "default", "via", peer, "dev", "ppp0", "metric", "1000",
            ],
            vec![
                "ip", "route", "add", "default", "via", peer, "dev", "ppp0", "table", "1000",
            ],
            vec!["ip", "rule", "add", "from", ip, "table", "1000"],
        ] {
            if !run(config, &args)? {
                cleanup(config)?;
                self.kill(config)?;
                return Ok(false);
            }
        }
        self.peer = peer.to_owned();
        Ok(true)
    }
    pub fn dns(&mut self, config: &Config, servers: &[String]) -> Result<bool, Error> {
        if servers.is_empty() {
            return Ok(false);
        }
        let mut args = vec!["resolvectl", "dns", "ppp0"];
        args.extend(servers.iter().map(String::as_str));
        if !run(config, &args)? {
            self.kill(config)?;
            return Ok(false);
        }
        let wlan_upstream = probe_wlan_upstream(config);
        let desired_default_route = desired_ppp_default_route(wlan_upstream);
        let default_route = default_route_arg(desired_default_route);
        if !run(
            config,
            &["resolvectl", "default-route", "ppp0", default_route],
        )? {
            self.kill(config)?;
            return Ok(false);
        }
        flush_dns_caches(config);
        self.dns_route
            .record_applied(desired_default_route, monotonic());
        eprintln!(
            "modem: configured ppp0 dns ({} server(s)), default-route={default_route} (wlan0_upstream={wlan_upstream})",
            servers.len()
        );
        Ok(true)
    }
    pub fn sync_dns_route(&mut self, config: &Config) -> bool {
        self.dns_route.sync_with(
            monotonic(),
            config.dns_sync_interval,
            || probe_wlan_upstream(config),
            |desired| {
                let arg = default_route_arg(desired);
                match run(config, &["resolvectl", "default-route", "ppp0", arg]) {
                    Ok(true) => {
                        flush_dns_caches(config);
                        eprintln!(
                            "modem: updated ppp0 default-route={arg} (wlan0_upstream={})",
                            !desired
                        );
                        true
                    }
                    Ok(false) => {
                        eprintln!("modem: resolvectl default-route ppp0 {arg} returned non-zero");
                        false
                    }
                    Err(error) => {
                        eprintln!("modem: resolvectl default-route ppp0 {arg} failed: {error}");
                        false
                    }
                }
            },
        )
    }
}
fn command(config: &Config, argv: Vec<OsString>) -> Result<CapturedCommand, Error> {
    Ok(CapturedCommand {
        launcher: config.launcher.clone(),
        cwd: std::env::current_dir()?,
        argv,
    })
}
fn capture(
    config: &Config,
    program: &Path,
    args: &[&str],
    timeout: Duration,
) -> Result<(bool, String), Error> {
    let mut output = tempfile::tempfile()?;
    let mut argv = vec![program.as_os_str().to_os_string()];
    argv.extend(args.iter().map(OsString::from));
    let mut child =
        command(config, argv)?.spawn_redirected(output.try_clone()?.into(), Stdio::null())?;
    let deadline = Instant::now() + timeout;
    let status = loop {
        if let Some(status) = child.process.try_wait()? {
            break status;
        }
        if Instant::now() >= deadline {
            let _ = child.process.kill();
            child.process.wait()?;
            return Err(std::io::Error::new(
                std::io::ErrorKind::TimedOut,
                format!("{} timeout", program.display()),
            )
            .into());
        }
        std::thread::sleep(Duration::from_millis(10));
    };
    output.rewind()?;
    let mut text = String::new();
    output.read_to_string(&mut text)?;
    Ok((status.success(), text))
}
fn query_resolvectl(config: &Config, args: &[&str]) -> Option<String> {
    match capture(config, &config.resolvectl, args, Duration::from_secs(2)) {
        Ok((true, stdout)) => Some(stdout),
        Ok((false, _)) => None,
        Err(error) => {
            eprintln!("modem: resolvectl {args:?} failed: {error}");
            None
        }
    }
}
pub fn probe_wlan_upstream(config: &Config) -> bool {
    evaluate_wlan_upstream(
        || std::fs::read_to_string(&config.proc_net_route).ok(),
        || query_resolvectl(config, &["dns", WLAN_INTERFACE]),
        || query_resolvectl(config, &["default-route", WLAN_INTERFACE]),
    )
}
fn flush_dns_caches(config: &Config) {
    match run(config, &["resolvectl", "flush-caches"]) {
        Ok(true) => {}
        Ok(false) => eprintln!("modem: resolvectl flush-caches returned non-zero"),
        Err(error) => eprintln!("modem: resolvectl flush-caches failed: {error}"),
    }
}
pub fn run(config: &Config, args: &[&str]) -> Result<bool, Error> {
    let mut argv = vec![config.sudo.clone().into_os_string()];
    argv.extend(args.iter().map(OsString::from));
    Ok(command(config, argv)?
        .spawn_discarded()?
        .process
        .wait()?
        .success())
}
pub fn cleanup(config: &Config) -> Result<(), Error> {
    run(config, &["ip", "route", "del", "default", "dev", "ppp0"])?;
    run(config, &["ip", "route", "flush", "table", "1000"])?;
    while run(config, &["ip", "rule", "del", "table", "1000"])? {}
    run(config, &["resolvectl", "revert", "ppp0"])?;
    Ok(())
}
pub fn interface(config: &Config) -> Result<(String, String), Error> {
    let (_ok, text) = capture(
        config,
        &config.ip,
        &["-4", "addr", "show", "ppp0"],
        Duration::from_secs(2),
    )?;
    for line in text.lines() {
        let parts: Vec<_> = line.split_whitespace().collect();
        if let Some(index) = parts.iter().position(|part| *part == "inet") {
            let address = |index: usize| {
                parts
                    .get(index + 1)
                    .and_then(|v| v.split('/').next())
                    .unwrap_or_default()
                    .to_owned()
            };
            return Ok((
                address(index),
                parts
                    .iter()
                    .position(|part| *part == "peer")
                    .map(address)
                    .unwrap_or_default(),
            ));
        }
    }
    Ok((String::new(), String::new()))
}

#[cfg(test)]
mod tests {
    use super::*;

    const ROUTE_HOME_WIFI_AND_LTE: &str = "\
Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\t\tMTU\tWindow\tIRTT
wlan0\t00000000\t0101A8C0\t0003\t0\t0\t600\t00000000\t0\t0\t0
ppp0\t00000000\t4040400A\t0003\t0\t0\t1000\t00000000\t0\t0\t0
wlan0\t0001A8C0\t00000000\t0001\t0\t0\t600\t00FFFFFF\t0\t0\t0
";

    const ROUTE_LTE_ONLY: &str = "\
Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\t\tMTU\tWindow\tIRTT
ppp0\t00000000\t4040400A\t0003\t0\t0\t1000\t00000000\t0\t0\t0
";

    const ROUTE_HOTSPOT_AP_AND_LTE: &str = "\
Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\t\tMTU\tWindow\tIRTT
ppp0\t00000000\t4040400A\t0003\t0\t0\t1000\t00000000\t0\t0\t0
wlan0\t002BA8C0\t00000000\t0001\t0\t0\t600\t00FFFFFF\t0\t0\t0
";

    #[test]
    fn scenario_1_home_wifi_and_lte_disables_ppp0_default_route() {
        let mut dns_queries = 0usize;
        let mut dr_queries = 0usize;
        let wlan_active = evaluate_wlan_upstream(
            || Some(ROUTE_HOME_WIFI_AND_LTE.to_owned()),
            || {
                dns_queries += 1;
                Some("Link 12 (wlan0): 192.168.1.1\n".to_owned())
            },
            || {
                dr_queries += 1;
                Some("Link 12 (wlan0): yes\n".to_owned())
            },
        );
        assert!(wlan_active);
        assert_eq!(dns_queries, 1);
        assert_eq!(dr_queries, 1);
        assert!(!desired_ppp_default_route(wlan_active));
        assert_eq!(
            default_route_arg(desired_ppp_default_route(wlan_active)),
            "no"
        );
    }

    #[test]
    fn scenario_2_outdoor_lte_only_enables_ppp0_and_skips_resolvectl() {
        let mut dns_queries = 0usize;
        let mut dr_queries = 0usize;
        let wlan_active = evaluate_wlan_upstream(
            || Some(ROUTE_LTE_ONLY.to_owned()),
            || {
                dns_queries += 1;
                Some("Link 12 (wlan0): 192.168.1.1\n".to_owned())
            },
            || {
                dr_queries += 1;
                Some("Link 12 (wlan0): yes\n".to_owned())
            },
        );
        assert!(!wlan_active);
        assert_eq!(dns_queries, 0, "must short-circuit before resolvectl dns");
        assert_eq!(
            dr_queries, 0,
            "must short-circuit before resolvectl default-route"
        );
        assert!(desired_ppp_default_route(wlan_active));
        assert_eq!(
            default_route_arg(desired_ppp_default_route(wlan_active)),
            "yes"
        );
    }

    #[test]
    fn scenario_3_hotspot_ap_mode_enables_ppp0_and_skips_resolvectl() {
        let mut dns_queries = 0usize;
        let mut dr_queries = 0usize;
        let wlan_active = evaluate_wlan_upstream(
            || Some(ROUTE_HOTSPOT_AP_AND_LTE.to_owned()),
            || {
                dns_queries += 1;
                Some("Link 12 (wlan0): 192.168.43.1\n".to_owned())
            },
            || {
                dr_queries += 1;
                Some("Link 12 (wlan0): yes\n".to_owned())
            },
        );
        assert!(!wlan_active);
        assert_eq!(dns_queries, 0);
        assert_eq!(dr_queries, 0);
        assert!(desired_ppp_default_route(wlan_active));
        assert_eq!(
            default_route_arg(desired_ppp_default_route(wlan_active)),
            "yes"
        );
    }

    #[test]
    fn scenario_4_wifi_without_dns_enables_ppp0_default_route() {
        let mut dns_queries = 0usize;
        let mut dr_queries = 0usize;
        let wlan_active = evaluate_wlan_upstream(
            || Some(ROUTE_HOME_WIFI_AND_LTE.to_owned()),
            || {
                dns_queries += 1;
                Some("Link 12 (wlan0):\n".to_owned())
            },
            || {
                dr_queries += 1;
                Some("Link 12 (wlan0): yes\n".to_owned())
            },
        );
        assert!(!wlan_active);
        assert_eq!(dns_queries, 1);
        assert_eq!(
            dr_queries, 0,
            "must short-circuit when wlan0 has no DNS servers"
        );
        assert!(desired_ppp_default_route(wlan_active));
        assert_eq!(
            default_route_arg(desired_ppp_default_route(wlan_active)),
            "yes"
        );
    }

    #[test]
    fn scenario_5_resolvectl_errors_and_empty_outputs_fail_safe_to_ppp0_yes() {
        // /proc/net/route read error
        assert!(desired_ppp_default_route(evaluate_wlan_upstream(
            || None,
            || unreachable!(),
            || unreachable!(),
        )));

        // resolvectl dns command failure (None)
        assert!(desired_ppp_default_route(evaluate_wlan_upstream(
            || Some(ROUTE_HOME_WIFI_AND_LTE.to_owned()),
            || None,
            || unreachable!(),
        )));

        // resolvectl dns empty output
        assert!(desired_ppp_default_route(evaluate_wlan_upstream(
            || Some(ROUTE_HOME_WIFI_AND_LTE.to_owned()),
            || Some(String::new()),
            || unreachable!(),
        )));

        // resolvectl default-route command failure (None)
        assert!(desired_ppp_default_route(evaluate_wlan_upstream(
            || Some(ROUTE_HOME_WIFI_AND_LTE.to_owned()),
            || Some("Link 12 (wlan0): 192.168.1.1\n".to_owned()),
            || None,
        )));

        // resolvectl default-route empty output or explicit "no"
        assert!(desired_ppp_default_route(evaluate_wlan_upstream(
            || Some(ROUTE_HOME_WIFI_AND_LTE.to_owned()),
            || Some("Link 12 (wlan0): 192.168.1.1\n".to_owned()),
            || Some(String::new()),
        )));
        assert!(desired_ppp_default_route(evaluate_wlan_upstream(
            || Some(ROUTE_HOME_WIFI_AND_LTE.to_owned()),
            || Some("Link 12 (wlan0): 192.168.1.1\n".to_owned()),
            || Some("Link 12 (wlan0): no\n".to_owned()),
        )));
    }

    #[test]
    fn scenario_6_idempotent_steady_state_and_bidirectional_transitions() {
        let mut state = DnsRouteState::default();
        let mut probes = 0usize;
        let mut applied_log: Vec<bool> = Vec::new();

        // Unregistered session does not probe or apply.
        assert!(!state.sync_with(
            10.0,
            5.0,
            || {
                probes += 1;
                true
            },
            |v| {
                applied_log.push(v);
                true
            },
        ));
        assert_eq!(probes, 0);
        assert!(applied_log.is_empty());

        // Initial registration at home Wi-Fi -> ppp0 default-route = no (false).
        state.record_applied(false, 100.0);

        // Ticks within 5s interval -> no probe, no apply.
        for t in [101.0, 102.0, 104.9] {
            assert!(!state.sync_with(
                t,
                5.0,
                || {
                    probes += 1;
                    true
                },
                |v| {
                    applied_log.push(v);
                    true
                },
            ));
        }
        assert_eq!(probes, 0);
        assert!(applied_log.is_empty());

        // Repeated steady-state ticks on home Wi-Fi -> probes run, 0 duplicate applies/flushes.
        for t in [105.0, 110.0, 115.0] {
            assert!(!state.sync_with(
                t,
                5.0,
                || {
                    probes += 1;
                    true
                },
                |v| {
                    applied_log.push(v);
                    true
                },
            ));
        }
        assert_eq!(probes, 3);
        assert!(applied_log.is_empty());
        assert_eq!(state.applied(), Some(false));

        // Transition: home Wi-Fi -> outdoor LTE (wlan0 down) => ppp0 default-route = yes (true) once.
        assert!(state.sync_with(
            120.0,
            5.0,
            || {
                probes += 1;
                false
            },
            |v| {
                applied_log.push(v);
                true
            },
        ));
        assert_eq!(applied_log, vec![true]);
        assert_eq!(state.applied(), Some(true));

        // Repeated outdoor LTE ticks => 0 duplicate applies/flushes.
        for t in [125.0, 130.0] {
            assert!(!state.sync_with(
                t,
                5.0,
                || {
                    probes += 1;
                    false
                },
                |v| {
                    applied_log.push(v);
                    true
                },
            ));
        }
        assert_eq!(applied_log, vec![true]);

        // Transition: outdoor LTE -> home Wi-Fi (wlan0 up) with a transient apply failure first,
        // then retry succeeds on the next interval.
        assert!(!state.sync_with(
            135.0,
            5.0,
            || {
                probes += 1;
                true
            },
            |v| {
                applied_log.push(v);
                false
            },
        ));
        assert_eq!(applied_log, vec![true, false]);
        assert_eq!(
            state.applied(),
            Some(true),
            "failed apply must preserve previous state for retry"
        );

        assert!(state.sync_with(
            140.0,
            5.0,
            || {
                probes += 1;
                true
            },
            |v| {
                applied_log.push(v);
                true
            },
        ));
        assert_eq!(applied_log, vec![true, false, false]);
        assert_eq!(state.applied(), Some(false));

        // Reset on PPP restart clears applied state.
        state.reset();
        assert_eq!(state.applied(), None);
    }

    #[test]
    fn parser_edge_cases() {
        // Non-zero mask (/8) or missing RTF_UP or RTF_REJECT must NOT count as default route.
        let tricky_routes = "\
Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\t\tMTU\tWindow\tIRTT
wlan0\t00000000\t0101A8C0\t0003\t0\t0\t600\t000000FF\t0\t0\t0
wlan0\t00000000\t0101A8C0\t0002\t0\t0\t600\t00000000\t0\t0\t0
wlan0\t00000000\t0101A8C0\t0203\t0\t0\t600\t00000000\t0\t0\t0
mywlan0\t00000000\t0101A8C0\t0003\t0\t0\t600\t00000000\t0\t0\t0
";
        assert!(!has_ipv4_default_route(tricky_routes, "wlan0"));

        // IPv6, scoped IPv6, DoT server name, and port tokens are recognized as valid DNS servers.
        assert!(resolvectl_has_dns_servers(
            "Link 12 (wlan0): 2001:4860:4860::8888",
            "wlan0"
        ));
        assert!(resolvectl_has_dns_servers(
            "Link 12 (wlan0): fe80::1%12",
            "wlan0"
        ));
        assert!(resolvectl_has_dns_servers(
            "Link 12 (wlan0): 1.1.1.1#cloudflare-dns.com",
            "wlan0"
        ));
        assert!(resolvectl_has_dns_servers(
            "Link 12 (wlan0): [2001:4860:4860::8888]:853#dns.google",
            "wlan0"
        ));
        assert!(resolvectl_has_dns_servers(
            "Link 12 (wlan0): 192.168.1.1:5353",
            "wlan0"
        ));
        assert!(!resolvectl_has_dns_servers(
            "Link 12 (wlan0): (none)",
            "wlan0"
        ));
        assert!(!resolvectl_has_dns_servers(
            "Link 14 (ppp0): 106.101.122.36",
            "wlan0"
        ));
        assert!(!resolvectl_is_default_route(
            "Link 14 (mywlan0): yes",
            "wlan0"
        ));
        assert!(!resolvectl_has_dns_servers(
            "Link 12 (wlan0): 192.168.1.1%bad",
            "wlan0"
        ));
        assert!(!resolvectl_has_dns_servers(
            "Link 12 (wlan0): fe80::1%",
            "wlan0"
        ));

        // Legacy Config JSON without new fields deserializes with defaults.
        let cfg: Config = serde_json::from_str(r#"{"state_wait_ms": 500}"#).unwrap();
        assert_eq!(cfg.state_wait_ms, 500);
        assert_eq!(cfg.resolvectl, Path::new("resolvectl"));
        assert_eq!(cfg.proc_net_route, Path::new("/proc/net/route"));
        assert_eq!(cfg.dns_sync_interval, 5.0);
    }
}
