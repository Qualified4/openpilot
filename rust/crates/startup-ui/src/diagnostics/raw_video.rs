//! Uncompressed pictures with their own times, as a Matroska stream for ffmpeg.
//!
//! ffmpeg's rawvideo input knows only a fixed rate, and the shipped build has no
//! filter that could set times later. It does read Matroska.

const UNKNOWN_SIZE: [u8; 8] = [0x01, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff];
const NANOSECONDS_PER_MILLISECOND: u64 = 1_000_000;

fn size(length: usize) -> [u8; 8] {
    (1_u64 << 56 | length as u64).to_be_bytes()
}

fn element(id: &[u8], data: &[u8]) -> Vec<u8> {
    [id, &size(data.len()), data].concat()
}

fn uint(id: &[u8], value: u64) -> Vec<u8> {
    element(id, &value.to_be_bytes())
}

/// The start of an endless RGBA stream. Picture times are in milliseconds;
/// `fps` is only the grid they usually fall on.
pub(super) fn header(width: u32, height: u32, fps: u32) -> Vec<u8> {
    let video = [
        uint(&[0xb0], width.into()),
        uint(&[0xba], height.into()),
        element(&[0x2e, 0xb5, 0x24], b"RGBA"),
    ]
    .concat();
    let track = [
        uint(&[0xd7], 1),                                                 // Track number.
        uint(&[0x73, 0xc5], 1),                                           // Track UID.
        uint(&[0x83], 1),                                                 // Video.
        uint(&[0x23, 0xe3, 0x83], 1_000_000_000 / u64::from(fps.max(1))), // Usual duration.
        element(&[0x86], b"V_UNCOMPRESSED"),
        element(&[0xe0], &video),
    ]
    .concat();
    [
        element(
            &[0x1a, 0x45, 0xdf, 0xa3],
            &element(&[0x42, 0x82], b"matroska"),
        ),
        vec![0x18, 0x53, 0x80, 0x67],
        UNKNOWN_SIZE.to_vec(),
        element(
            &[0x15, 0x49, 0xa9, 0x66],
            &uint(&[0x2a, 0xd7, 0xb1], NANOSECONDS_PER_MILLISECOND),
        ),
        element(&[0x16, 0x54, 0xae, 0x6b], &element(&[0xae], &track)),
    ]
    .concat()
}

/// What goes before the `length` bytes of one picture.
pub(super) fn picture(milliseconds: u64, length: usize) -> Vec<u8> {
    // Track 1, at the cluster's own time, a key picture.
    const BLOCK: [u8; 4] = [0x81, 0x00, 0x00, 0x80];
    let time = uint(&[0xe7], milliseconds);
    let block_size = size(BLOCK.len() + length);
    let cluster_size = size(time.len() + 1 + block_size.len() + BLOCK.len() + length);
    [
        &[0x1f, 0x43, 0xb6, 0x75][..],
        &cluster_size,
        &time,
        &[0xa3],
        &block_size,
        &BLOCK,
    ]
    .concat()
}
