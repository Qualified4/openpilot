use super::{
    manifest::{Blob, DeviceValue, Expression, Space, View},
    Allocation, Device,
};
use crate::{hcq_vm::Memory, model_delivery::Sha256Hasher, Error};
use std::io::{Read, Seek, SeekFrom};

#[derive(Clone, Copy)]
pub(super) enum Bound {
    Host { address: u64, bytes: u64 },
    Device(Allocation),
}
impl Bound {
    pub fn address(self, offset: u64, space: Space) -> Result<u64, Error> {
        let (base, bytes) = match self {
            Self::Host { address, bytes } => (address, bytes),
            Self::Device(value) => (
                match space {
                    Space::Host => value.host,
                    Space::Device => value.device,
                },
                value.bytes,
            ),
        };
        if offset > bytes {
            return Err(Error::Contract("HCQ view outside buffer"));
        }
        base.checked_add(offset)
            .ok_or(Error::Contract("HCQ buffer address overflow"))
    }
    pub fn write(
        self,
        offset: u64,
        data: &[u8],
        memory: &mut Memory,
        device: &mut impl Device,
    ) -> Result<(), Error> {
        let bytes = match self {
            Self::Host { bytes, .. } => bytes,
            Self::Device(value) => value.bytes,
        };
        if offset
            .checked_add(
                u64::try_from(data.len())
                    .map_err(|_| Error::Contract("HCQ write size overflow"))?,
            )
            .is_none_or(|end| end > bytes)
        {
            return Err(Error::Contract("HCQ model write outside buffer"));
        }
        match self {
            Self::Host { .. } => memory.write(self.address(offset, Space::Host)?, data),
            Self::Device(value) => device.write(value, offset, data),
        }
    }
}
pub(super) fn buffer(buffers: &[Bound], view: View) -> Result<Bound, Error> {
    buffers
        .get(view.buffer)
        .copied()
        .ok_or(Error::Contract("HCQ buffer index out of range"))
}
pub(super) fn expression(
    value: &Expression,
    buffers: &[Bound],
    bindings: &[Allocation],
    scratch_waves: Option<u64>,
) -> Result<u64, Error> {
    let eval = |value: &Expression| expression(value, buffers, bindings, scratch_waves);
    let shift = |value: &Expression| {
        u32::try_from(eval(value)?).map_err(|_| Error::Contract("HCQ link shift overflow"))
    };
    Ok(match value {
        Expression::Constant { value } => *value,
        Expression::Binding {
            slot,
            offset,
            space,
        } => {
            let allocation = bindings
                .get(*slot)
                .ok_or(Error::Contract("HCQ binding index out of range"))?;
            Bound::Device(*allocation).address(*offset, *space)?
        }
        Expression::Address { view, space } => {
            buffer(buffers, *view)?.address(view.offset, *space)?
        }
        Expression::Add { left, right } => eval(left)?
            .checked_add(eval(right)?)
            .ok_or(Error::Contract("HCQ link addition overflow"))?,
        Expression::Shr { left, right } => eval(left)?
            .checked_shr(shift(right)?)
            .ok_or(Error::Contract("HCQ link shift outside width"))?,
        Expression::Shl { left, right } => eval(left)?
            .checked_shl(shift(right)?)
            .ok_or(Error::Contract("HCQ link shift outside width"))?,
        Expression::Or { left, right } => eval(left)? | eval(right)?,
        Expression::And { left, right } => eval(left)? & eval(right)?,
        Expression::Device {
            value: DeviceValue::ScratchWaves,
        } => scratch_waves.ok_or(Error::Contract("HCQ device has no scratch wave count"))?,
    })
}
pub(super) fn load_blob(
    file: &mut std::fs::File,
    blob: &Blob,
    mut write: impl FnMut(u64, &[u8]) -> Result<(), Error>,
) -> Result<(), Error> {
    if blob
        .offset
        .checked_add(blob.bytes)
        .is_none_or(|end| file.metadata().map_or(true, |m| end > m.len()))
    {
        return Err(Error::Contract("HCQ artifact blob outside file"));
    }
    file.seek(SeekFrom::Start(blob.offset))?;
    let mut bytes = vec![
        0;
        usize::try_from(blob.bytes.min(256 << 10))
            .map_err(|_| Error::Contract("HCQ blob size overflow"))?
    ];
    let mut offset = 0;
    let mut digest = Sha256Hasher::new();
    while offset < blob.bytes {
        let size = usize::try_from((blob.bytes - offset).min(bytes.len() as u64))
            .map_err(|_| Error::Contract("HCQ chunk size overflow"))?;
        file.read_exact(&mut bytes[..size])?;
        digest.update(&bytes[..size]);
        write(offset, &bytes[..size])?;
        offset += size as u64;
    }
    if digest.finish_hex() != blob.sha256 {
        return Err(Error::Contract("HCQ artifact blob digest mismatch"));
    }
    Ok(())
}

/// One verified, still-open PKL. No path cache or caller-provided digest can
/// stand in for reading the bytes. Reject replacement or writes during load.
pub struct VerifiedPkl {
    pub(super) file: std::fs::File,
    path: std::path::PathBuf,
    stamp: Stamp,
    digest: String,
}

#[derive(PartialEq)]
struct Stamp {
    dev: u64,
    ino: u64,
    bytes: u64,
    modified: (i64, i64),
    changed: (i64, i64),
}
impl From<std::fs::Metadata> for Stamp {
    fn from(m: std::fs::Metadata) -> Self {
        use std::os::unix::fs::MetadataExt;
        Self {
            dev: m.dev(),
            ino: m.ino(),
            bytes: m.len(),
            modified: (m.mtime(), m.mtime_nsec()),
            changed: (m.ctime(), m.ctime_nsec()),
        }
    }
}
#[cfg(test)]
thread_local! { pub(super) static FULL_HASHES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) }; }

impl VerifiedPkl {
    pub(crate) fn open(path: &std::path::Path, bytes: u64, expected: &str) -> Result<Self, Error> {
        let mut file = std::fs::File::open(path)?;
        let stamp = Stamp::from(file.metadata()?);
        if stamp.bytes != bytes {
            return Err(Error::Contract("HCQ artifact size mismatch"));
        }
        let started = std::time::Instant::now();
        #[cfg(test)]
        FULL_HASHES.with(|n| n.set(n.get() + 1));
        let digest = crate::model_delivery::sha256_reader(&mut file)?;
        crate::worker_progress::duration("verify_sha", started.elapsed());
        let verified = Self {
            file,
            path: path.into(),
            stamp,
            digest,
        };
        verified.check(bytes, expected)?;
        Ok(verified)
    }
    pub(super) fn check(&self, bytes: u64, expected: &str) -> Result<(), Error> {
        if self.digest != expected || self.stamp.bytes != bytes {
            return Err(Error::Contract("HCQ artifact digest mismatch"));
        }
        if Stamp::from(self.file.metadata()?) != self.stamp
            || Stamp::from(self.path.metadata()?) != self.stamp
        {
            return Err(Error::Contract(
                "HCQ artifact changed during verification or upload",
            ));
        }
        Ok(())
    }
}
