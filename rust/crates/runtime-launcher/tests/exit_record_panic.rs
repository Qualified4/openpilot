//! One test per process: it replaces the global panic hook.
use openpilot_runtime_launcher::exit_record;
use std::fs;

#[test]
fn a_panic_is_recorded_with_its_location_and_bounded() {
    let dir = tempfile::tempdir().unwrap();
    let record = dir.path().join("exit.txt");
    std::env::set_var(exit_record::ENV, &record);
    exit_record::record_panics();
    assert!(std::panic::catch_unwind(|| panic!("stdout gone")).is_err());
    let text = fs::read_to_string(&record).unwrap();
    assert!(text.starts_with("panic: panicked at "), "{text}");
    assert!(text.contains("exit_record_panic.rs"), "{text}");
    assert!(text.ends_with("stdout gone"), "{text}");

    let long = "é".repeat(exit_record::LIMIT);
    let result = std::panic::catch_unwind(|| panic!("{long}"));
    assert!(result.is_err());
    let text = fs::read_to_string(&record).unwrap();
    assert!(text.len() <= exit_record::LIMIT && text.len() > exit_record::LIMIT - 4);
}
