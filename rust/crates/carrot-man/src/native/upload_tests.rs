use super::*;
use std::{
    io,
    net::{Ipv4Addr, TcpListener},
    os::unix::fs::PermissionsExt,
};

#[test]
fn unpaired_diagnostics_skip_every_network_destination() {
    let root = tempfile::tempdir().unwrap();
    let trap = TcpListener::bind("127.0.0.1:0").unwrap();
    trap.set_nonblocking(true).unwrap();
    let settings = root.path().join("web_settings.json");
    fs::write(
        &settings,
        serde_json::json!({"web_upload_url":format!("http://{}", trap.local_addr().unwrap())})
            .to_string(),
    )
    .unwrap();
    let private = root.path().join("private_upload.json");
    fs::write(&private, "{\"url\":\"http://invalid.test/\",\"username\":\"fixture-user\",\"password\":\"fixture-secret\"}").unwrap();
    fs::set_permissions(&private, fs::Permissions::from_mode(0o600)).unwrap();
    let params = Params::open(&root.path().join("params"), "d").unwrap();
    let config = Config {
        params_root: None,
        memory_root: root.path().join("memory"),
        prefix: "d".into(),
        bind: Ipv4Addr::LOCALHOST,
        udp_port: 0,
        tcp_port: 0,
        http_port: 0,
        route_port: 0,
        kisa_port: 0,
        command_port: 0,
        broadcast_port: 0,
        geos_library: None,
        data_root: root.path().to_owned(),
        repo_root: root.path().to_owned(),
        web_settings: settings,
    };
    let upload = Upload {
        config: &config,
        params: &params,
    };
    // A configured web upload server and WebDAV account are no longer diagnostic
    // destinations (#280); without Road Viewer pairing nothing is sent at all.
    fs::create_dir_all(root.path().join("media")).unwrap();
    fs::write(root.path().join("media/tmux.log"), "tmux").unwrap();
    let event = upload.road_viewer_event("exception", Some("evt"));
    assert!(event.skipped && event.handled() && event.error == "disconnected");
    let snapshot = upload.road_viewer_snapshot(Some("snap"), "onroad_60s");
    assert!(snapshot.skipped && snapshot.handled());
    assert!(!upload.road_viewer_event("bogus", None).handled());
    assert!(matches!(trap.accept(), Err(error) if error.kind() == io::ErrorKind::WouldBlock));
    let toggles = snapshot::toggle_values(&params);
    assert!(!toggles.is_empty());
    assert!(!serde_json::Value::Object(toggles)
        .to_string()
        .contains("fixture-secret"));
}
