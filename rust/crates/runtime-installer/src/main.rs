fn main() {
    use openpilot_update_notify::CONTEXT_ENV;

    // Optional launcher metadata stays outside the transaction's argument/schema.
    let mut arguments: Vec<_> = std::env::args_os().skip(1).collect();
    if let Some(context) = arguments
        .last()
        .and_then(|arg| arg.to_str())
        .and_then(|arg| arg.strip_prefix("--notify-context="))
    {
        std::env::set_var(CONTEXT_ENV, context);
        arguments.pop();
    }
    let mut args = arguments.into_iter().peekable();
    let mode = args
        .peek()
        .and_then(|arg| arg.to_str())
        .filter(|arg| *arg == "--stage-update" || *arg == "--adopt-update")
        .map(str::to_owned);
    let activate = std::env::args_os()
        .nth(1)
        .is_some_and(|arg| arg == "--activate-update");
    let rollback = args.peek().is_some_and(|arg| arg == "--rollback-delta");
    if activate || rollback {
        if let Err(error) = activate_update(args.skip(1), rollback) {
            eprintln!("runtime installer: {error}");
            std::process::exit(1);
        }
        return;
    }
    let result = if let Some(mode) = mode {
        args.next();
        let mut arguments: Vec<_> = args.collect();
        if mode == "--adopt-update" {
            arguments.extend(["--target".into(), "HEAD".into()]);
        }
        openpilot_runtime_installer::transaction::StageOptions::parse(arguments.into_iter())
            .and_then(|options| {
                let sha = if mode == "--adopt-update" {
                    openpilot_runtime_installer::transaction::adopt(
                        options,
                        &openpilot_runtime_installer::CurlDownload,
                    )?
                } else {
                    openpilot_runtime_installer::transaction::prepare(
                        options,
                        &openpilot_runtime_installer::CurlDownload,
                    )?
                };
                println!("Complete native source/package update staged for {sha}; reboot required");
                Ok(())
            })
    } else {
        openpilot_runtime_installer::Options::parse(args).and_then(|options| {
            let result = openpilot_runtime_installer::run(
                &options,
                &openpilot_runtime_installer::CurlDownload,
            );
            if let (Err(error), Some(path)) = (&result, &options.failure_file) {
                openpilot_runtime_installer::write_failure(path, error);
            }
            result
        })
    };
    match result {
        Ok(()) => println!("Runtime package verified for checkout"),
        Err(error) => {
            eprintln!("runtime installer: {error}");
            std::process::exit(1);
        }
    }
}

/// `--activate-update --root ROOT --staging STAGING`: exchange a staged update
/// now, from outside the running checkout (scripts/runtime_transition.sh after
/// it stopped the runtime). A failed exchange moves the update to
/// `rejected-<sha>` and leaves ROOT as it was.
fn activate_update(
    mut args: impl Iterator<Item = std::ffi::OsString>,
    rollback: bool,
) -> openpilot_runtime_installer::Result<()> {
    use std::path::PathBuf;
    let usage = || {
        openpilot_runtime_installer::invalid(
            "usage: openpilot-runtime-install --activate-update --root ROOT --staging STAGING",
        )
    };
    let (mut root, mut staging) = (None, None);
    while let Some(arg) = args.next() {
        match arg.to_str() {
            Some("--root") if root.is_none() => root = args.next().map(PathBuf::from),
            Some("--staging") if staging.is_none() => staging = args.next().map(PathBuf::from),
            _ => return Err(usage()),
        }
    }
    let (root, staging) = (root.ok_or_else(usage)?, staging.ok_or_else(usage)?);
    let params = root
        .parent()
        .unwrap_or(std::path::Path::new("/data"))
        .join("params");
    use openpilot_runtime_installer::transaction;
    if rollback {
        return transaction::rollback_delta(
            &root,
            &staging,
            &std::env::var("CARROT_ROLLBACK_REASON").unwrap_or_else(|_| "returned by hand".into()),
        );
    }
    match transaction::activate(&root, &staging, &params) {
        Ok(true) => {
            println!("Update exchanged: the next boot starts it");
            Ok(())
        }
        Ok(false) => Err(openpilot_runtime_installer::invalid(
            "no staged update for this checkout",
        )),
        Err(error) => {
            let reason = format!("Update not installed: {error}");
            match transaction::reject(&root, &staging, &reason) {
                Ok(rejected) => eprintln!("staged update moved to {}", rejected.display()),
                Err(error) => eprintln!("staged update left in place: {error}"),
            }
            Err(error)
        }
    }
}
