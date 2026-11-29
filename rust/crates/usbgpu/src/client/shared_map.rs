use crate::Error;
use rustix::mm::{mmap, munmap, MapFlags, ProtFlags};
use std::{ffi::c_void, fs::File, ptr::NonNull};

/// The worker's shared file mapped into this process, as carrot's client maps
/// it: inputs are copied straight into the pages the worker reads.
pub(super) struct SharedMap {
    address: NonNull<c_void>,
    len: usize,
}

// SAFETY: the mapping belongs to this value alone. Writes need `&mut self`,
// and the worker touches the pages only between a request and its reply.
unsafe impl Send for SharedMap {}
unsafe impl Sync for SharedMap {}

impl SharedMap {
    pub(super) fn new(file: &File, len: usize) -> Result<Self, Error> {
        // SAFETY: a fresh shared mapping of a file the worker already sized to
        // `len` (checked by the caller); nothing else aliases it.
        let address = unsafe {
            mmap(
                std::ptr::null_mut(),
                len,
                ProtFlags::READ | ProtFlags::WRITE,
                MapFlags::SHARED,
                file,
                0,
            )
        }
        .map_err(std::io::Error::from)?;
        Ok(Self {
            address: NonNull::new(address).ok_or(Error::Contract("worker shared map"))?,
            len,
        })
    }

    fn at(&self, offset: usize, len: usize) -> Result<*mut u8, Error> {
        if offset.checked_add(len).is_none_or(|end| end > self.len) {
            return Err(Error::Contract("worker shared map bounds"));
        }
        // SAFETY: offset + len lies inside the mapping.
        Ok(unsafe { self.address.as_ptr().cast::<u8>().add(offset) })
    }

    pub(super) fn write(&mut self, offset: usize, bytes: &[u8]) -> Result<(), Error> {
        let target = self.at(offset, bytes.len())?;
        // SAFETY: in bounds; a caller's slice never points into this mapping.
        unsafe { std::ptr::copy_nonoverlapping(bytes.as_ptr(), target, bytes.len()) };
        Ok(())
    }

    pub(super) fn read(&self, offset: usize, bytes: &mut [u8]) -> Result<(), Error> {
        let source = self.at(offset, bytes.len())?;
        // SAFETY: in bounds; the worker finished writing before it replied.
        unsafe { std::ptr::copy_nonoverlapping(source, bytes.as_mut_ptr(), bytes.len()) };
        Ok(())
    }
}

impl Drop for SharedMap {
    fn drop(&mut self) {
        // SAFETY: unmaps exactly the region `new` mapped; no slice outlives it.
        let _ = unsafe { munmap(self.address.as_ptr(), self.len) };
    }
}
