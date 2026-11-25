fn main() -> std::process::ExitCode {
    if let Err(error) = openpilot_ccnc_lane_type::run() {
        eprintln!("ccnc_lane_type: {error:#}");
        if std::path::Path::new("/TICI").is_file() {
            if let Err(error) = std::fs::write("/dev/shm/ccnc_lane_type.failed", b"worker failed\n")
            {
                eprintln!("ccnc_lane_type: failure marker: {error}");
            }
        }
        return std::process::ExitCode::FAILURE;
    }
    std::process::ExitCode::SUCCESS
}
