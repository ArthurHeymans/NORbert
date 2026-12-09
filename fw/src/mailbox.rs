//! The firmware side of fw_mailbox: jobs queued by `CMD_FWCALL` and the
//! status word `CMD_FWSTAT` returns.

use core::ptr::{read_volatile, write_volatile};

use norbert_proto::fw::{self, Status};

const MB_CTRL: *mut u32 = 0x2000_0800 as *mut u32;
const MB_STATUS: *mut u32 = 0x2000_0804 as *mut u32;
const MB_DATA: *const u8 = 0x2000_0C00 as *const u8;

/// A queued call: the job byte and its payload length.
#[derive(Clone, Copy)]
pub struct Call {
    pub job: u8,
    pub len: usize,
}

pub struct Mailbox;

impl Mailbox {
    pub fn pending(&self) -> Option<Call> {
        let ctrl = unsafe { read_volatile(MB_CTRL) };
        (ctrl & 1 != 0).then_some(Call {
            job: (ctrl >> 8) as u8,
            len: ((ctrl >> 16) & 0x3FF) as usize,
        })
    }

    /// Copy the payload of the pending call into `buf`.
    pub fn payload<'a>(&self, call: Call, buf: &'a mut [u8; fw::MAX_PAYLOAD]) -> &'a [u8] {
        let len = call.len.min(fw::MAX_PAYLOAD);
        for (i, b) in buf[..len].iter_mut().enumerate() {
            *b = unsafe { read_volatile(MB_DATA.add(i)) };
        }
        &buf[..len]
    }

    /// Mark the call as taken, reporting `status` from now on.
    pub fn take(&self, status: Status) {
        self.report(status);
        unsafe { write_volatile(MB_CTRL, 1) };
    }

    pub fn report(&self, status: Status) {
        unsafe { write_volatile(MB_STATUS, u32::from_le_bytes(status.encode())) };
    }
}
