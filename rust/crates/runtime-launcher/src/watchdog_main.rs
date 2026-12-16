use std::io::Write as _;

fn main() -> std::process::ExitCode {
    match openpilot_runtime_launcher::watchdog::main() {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(error) => {
            // A closed stderr (tmux gone at shutdown) must not panic.
            let _ = writeln!(std::io::stderr(), "{error}");
            std::process::ExitCode::FAILURE
        }
    }
}
