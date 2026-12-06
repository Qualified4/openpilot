#![cfg(target_os = "linux")]

use std::process::{Command, Stdio};

#[test]
fn manager_children_inherit_little_cores_and_can_pin_to_big_cores() {
    let probe = |cpu: u32| {
        Command::new("taskset")
            .args(["-c", "--", &cpu.to_string(), "true"])
            .stderr(Stdio::null())
            .status()
            .expect("Linux affinity test requires taskset")
            .success()
    };
    let little: Vec<_> = (0..4).filter(|&cpu| probe(cpu)).collect();
    let big: Vec<_> = (4..8).filter(|&cpu| probe(cpu)).collect();
    if little.is_empty() || big.is_empty() {
        eprintln!("CPU topology unavailable: little={little:?}, big={big:?}");
        return;
    }

    // The second shell inherits the manager's mask. The third shell is a
    // dedicated daemon: taskset uses sched_setaffinity on that shell's PID.
    let script = r#"
set -eu
awk '/^Cpus_allowed_list:/ { print $2 }' /proc/$$/status
sh -c 'awk "/^Cpus_allowed_list:/ { print \$2 }" /proc/$$/status'
sh -ec '
    taskset -pc "$1" "$$" >/dev/null
    awk "/^Cpus_allowed_list:/ { print \$2 }" /proc/$$/status
' sh "$1"
"#;
    for core in big {
        let output = Command::new("taskset")
            .args(["-c", "--", "0-3", "sh", "-c", script, "sh"])
            .arg(core.to_string())
            .output()
            .unwrap();
        assert!(output.status.success(), "{output:?}");
        let stdout = String::from_utf8(output.stdout).unwrap();
        let masks: Vec<_> = stdout.lines().collect();
        assert_eq!(masks.len(), 3, "{stdout}");
        assert_eq!(masks[0], masks[1]);
        assert_eq!(masks[2], core.to_string());
        let inherited: Vec<u32> = masks[0]
            .split(',')
            .flat_map(|range| {
                let (first, last) = range.split_once('-').unwrap_or((range, range));
                first.parse().unwrap()..=last.parse().unwrap()
            })
            .collect();
        assert_eq!(inherited, little);
        eprintln!("manager/child: {}; dedicated child: {}", masks[0], masks[2]);
    }
}
