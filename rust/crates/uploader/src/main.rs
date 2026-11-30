use std::process::ExitCode;
fn main() -> ExitCode {
    // comma upload is removed from this branch (#320): the uploader never sends logs or video,
    // whatever the arguments, Params or environment. The manager does not register it either.
    eprintln!("uploader: comma upload is removed from this build; not uploading");
    ExitCode::SUCCESS
}
