use openpilot_cweb_push::{cli::Options, native::Native, netlink::Monitor, Error, Reporter};
use std::{
    io::Write,
    process::ExitCode,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
};

fn run() -> Result<(), Error> {
    let Some(options) = Options::parse()? else {
        return Ok(());
    };
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;
    if !options.once && !options.config.dry_run {
        let root = std::env::var_os("OPENPILOT_ROOT")
            .unwrap_or_else(|| openpilot_update_notify::ROOT.into());
        openpilot_cweb_push::update_sender::managed(root.into(), Arc::clone(&stop));
    }
    let mut io = Native::new(
        options.fixture_ip,
        options.config.credentials.clone().into(),
        Arc::clone(&stop),
    )?;
    let mut reporter = Reporter::new(options.config);
    let monitor = Monitor::open();
    println!(
        "[cweb_push] starting road_viewer heartbeat iface={} port={} interval={}s netlink={}",
        reporter.config.iface,
        reporter.config.port,
        reporter.config.heartbeat_interval_s,
        if monitor.available() { "True" } else { "False" }
    );
    std::io::stdout().flush()?;
    reporter.step(&mut io, false)?;
    if options.once {
        return Ok(());
    }
    // ccnc-hda1 run_forever: wake on a Netlink IPv4 change or the next state check.
    while !stop.load(Ordering::Relaxed) {
        let wait = reporter.next_wait_s(&io, monitor.available());
        let event = monitor.wait(wait, &stop);
        if stop.load(Ordering::Relaxed) {
            break;
        }
        reporter.step(&mut io, event)?;
    }
    Ok(())
}
fn main() -> ExitCode {
    let mut args = std::env::args_os().skip(1);
    match args.next().as_deref().and_then(std::ffi::OsStr::to_str) {
        Some(openpilot_update_notify::SENDER_MODE) => {
            let Some(root) = args.next() else {
                return ExitCode::FAILURE;
            };
            let stop = Arc::new(AtomicBool::new(false));
            for signal in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
                if signal_hook::flag::register(signal, Arc::clone(&stop)).is_err() {
                    return ExitCode::FAILURE;
                }
            }
            openpilot_cweb_push::update_sender::run(root.into(), true, &stop);
            return ExitCode::SUCCESS;
        }
        Some("--update-notify-signal") => {
            openpilot_cweb_push::update_sender::shell_signal(args);
            return ExitCode::SUCCESS;
        }
        _ => (),
    }
    match openpilot_managed_entry::runtime(
        "openpilot.selfdrive.carrot.cweb_push",
        "cweb_push",
        || match run() {
            Ok(()) | Err(Error::Stopped) => Ok(()),
            Err(error) => Err(openpilot_managed_entry::StepError::raised(error)),
        },
    ) {
        Ok(_) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("cweb_push: {error}");
            ExitCode::FAILURE
        }
    }
}
