//! Shared HDA1 scope used by the fingerprint, manager and CCNC renderer.

pub const CLUSTER_RX: u32 = 1 << 20;
pub const SERVICE: &str = "customReserved3";
pub const FAILURE_MARKER: &str = "/dev/shm/ccnc_mapd.failed";

pub fn hda1_cluster(flags: u32, ext_flags: u32, longitudinal: bool) -> bool {
    const HDA2: u32 = 1;
    const CAMERA_SCC: u32 = 1 << 3;
    const CANFD: u32 = 1 << 13;
    flags & (CANFD | CAMERA_SCC | HDA2) == (CANFD | CAMERA_SCC)
        && ext_flags & CLUSTER_RX != 0
        && longitudinal
}
