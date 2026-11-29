use std::net::Ipv4Addr;

pub fn strip(value: &str) -> &str {
    value.trim_matches(|c: char| c.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&c))
}
pub fn usable_ip(value: &str) -> String {
    let text = strip(value);
    match text.parse::<Ipv4Addr>() {
        Ok(ip)
            // Road Viewer only records RFC1918 LAN addresses (10/8,
            // 172.16/12, 192.168/16); CGNAT/public LTE addresses are skipped.
            if ip.is_private() =>
        {
            text.into()
        }
        _ => String::new(),
    }
}
pub fn meaningful_id(value: &str) -> String {
    let text = strip(value);
    match text.to_lowercase().as_str() {
        "" | "unknown" | "none" | "null" | "unregistereddevice" => String::new(),
        _ => text.into(),
    }
}
pub fn maximum(left: f64, right: f64) -> f64 {
    if right > left {
        right
    } else {
        left
    }
}
pub fn minimum(left: f64, right: f64) -> f64 {
    if right < left {
        right
    } else {
        left
    }
}
