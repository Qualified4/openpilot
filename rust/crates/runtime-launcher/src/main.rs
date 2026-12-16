use openpilot_runtime_launcher::exit_record;
use std::io::Write as _;

fn main() -> std::process::ExitCode {
    exit_record::record_panics();
    match openpilot_runtime_launcher::bootstrap::main() {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(error) => {
            let message = format!("native startup: {error}");
            exit_record::record_unless_present(&message);
            let _ = writeln!(std::io::stderr(), "{message}");
            std::process::ExitCode::FAILURE
        }
    }
}
