use crate::Error;
use std::process::ExitCode;

pub fn main(supervise: bool) -> ExitCode {
    match run(supervise) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("athena: {error}");
            ExitCode::FAILURE
        }
    }
}
fn run(supervise: bool) -> Result<(), Error> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args == ["--help"] {
        println!("Native Athena RPC/transfers and reconnect runtime; use openpilot-manage-athenad for restart supervision. Paths follow Params/Paths and OPENPILOT_BASEDIR (default current directory).");
        return Ok(());
    }
    if !args.is_empty() {
        return Err(Error::Contract("unexpected argument"));
    }
    // comma Connect is removed from this branch (#320): athenad and manage_athenad never connect,
    // whatever the Params or environment. The manager does not start them either.
    eprintln!("athena: comma connect is removed from this build; not connecting");
    let _ = supervise;
    Ok(())
}
