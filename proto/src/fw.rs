//! Firmware jobs started with `CMD_FWCALL` and reported by `CMD_FWSTAT`.

/// Largest `CMD_FWCALL` payload; the mailbox holds one 512-byte sector.
pub const MAX_PAYLOAD: usize = 512;

pub const FWCALL_QUEUED: u8 = 0x01;
pub const FWCALL_BUSY: u8 = 0x02;
pub const FWCALL_REJECTED: u8 = 0x03;

pub const FW_STATE_ABSENT: u8 = 0x80;
pub const FW_STATE_IDLE: u8 = 0x81;
pub const FW_STATE_QUEUED: u8 = 0x82;
pub const FW_STATE_BUSY: u8 = 0x83;
pub const FW_STATE_DONE: u8 = 0x84;
pub const FW_STATE_FAILED: u8 = 0x85;

/// A job the firmware runs on behalf of a host.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum Job {
    /// Apply the boot defaults on the TF card, as at power-on. No payload.
    Apply = 0x01,
    /// Copy the image named by the payload (a boot manifest) from DDR3 to
    /// the TF card, then write the manifest.
    Save = 0x02,
}

impl Job {
    pub const fn from_u8(value: u8) -> Option<Self> {
        match value {
            0x01 => Some(Self::Apply),
            0x02 => Some(Self::Save),
            _ => None,
        }
    }

    pub const fn name(self) -> &'static str {
        match self {
            Self::Apply => "apply",
            Self::Save => "save",
        }
    }
}

/// Why a job failed. Never zero, so `0` in the status word means "no error".
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum Error {
    /// No card in the slot.
    NoCard = 0x01,
    /// The card did not initialize or a block transfer failed.
    Card = 0x02,
    /// No FAT16/FAT32 volume, or a filesystem operation failed.
    Filesystem = 0x03,
    /// The card has no boot manifest.
    NoManifest = 0x04,
    /// The boot manifest or `CMD_FWCALL` payload is malformed.
    BadManifest = 0x05,
    /// The image file is missing or shorter than the manifest says.
    Image = 0x06,
    /// Port 0 stopped answering.
    Port = 0x07,
    /// A replayed request got a reply other than the one recorded.
    Rejected = 0x08,
    /// Unknown job.
    BadJob = 0x09,
    /// DDR3 is not initialized.
    Ddr = 0x0A,
    /// Another host started emulation while the job was writing DDR3.
    Interrupted = 0x0B,
}

impl Error {
    pub const fn from_u8(value: u8) -> Option<Self> {
        Some(match value {
            0x01 => Self::NoCard,
            0x02 => Self::Card,
            0x03 => Self::Filesystem,
            0x04 => Self::NoManifest,
            0x05 => Self::BadManifest,
            0x06 => Self::Image,
            0x07 => Self::Port,
            0x08 => Self::Rejected,
            0x09 => Self::BadJob,
            0x0A => Self::Ddr,
            0x0B => Self::Interrupted,
            _ => return None,
        })
    }

    pub const fn message(self) -> &'static str {
        match self {
            Self::NoCard => "no TF card",
            Self::Card => "TF card I/O failed",
            Self::Filesystem => "no usable FAT volume",
            Self::NoManifest => "no boot manifest on the card",
            Self::BadManifest => "malformed boot manifest",
            Self::Image => "image file missing or short",
            Self::Port => "Protocol 9 port timed out",
            Self::Rejected => "a configuration request was rejected",
            Self::BadJob => "unknown job",
            Self::Ddr => "DDR3 not initialized",
            Self::Interrupted => "emulation was started during the job",
        }
    }
}

/// Where a job is.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum State {
    /// The board has no firmware.
    Absent,
    Idle,
    Queued,
    Busy {
        progress: u8,
    },
    Done,
    Failed(Error),
}

/// The 4-byte `CMD_FWSTAT` reply: state, job, error, progress (0-100).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Status {
    pub state: State,
    pub job: Option<Job>,
}

impl Status {
    pub const IDLE: Self = Self {
        state: State::Idle,
        job: None,
    };

    pub const fn decode(bytes: [u8; 4]) -> Option<Self> {
        let [state, job, error, progress] = bytes;
        let state = match state {
            FW_STATE_ABSENT => State::Absent,
            FW_STATE_IDLE => State::Idle,
            FW_STATE_QUEUED => State::Queued,
            FW_STATE_BUSY => State::Busy { progress },
            FW_STATE_DONE => State::Done,
            FW_STATE_FAILED => match Error::from_u8(error) {
                Some(error) => State::Failed(error),
                None => return None,
            },
            _ => return None,
        };
        Some(Self {
            state,
            job: Job::from_u8(job),
        })
    }

    pub const fn encode(self) -> [u8; 4] {
        let (state, error, progress) = match self.state {
            State::Absent => (FW_STATE_ABSENT, 0, 0),
            State::Idle => (FW_STATE_IDLE, 0, 0),
            State::Queued => (FW_STATE_QUEUED, 0, 0),
            State::Busy { progress } => (FW_STATE_BUSY, 0, progress),
            State::Done => (FW_STATE_DONE, 0, 100),
            State::Failed(error) => (FW_STATE_FAILED, error as u8, 0),
        };
        let job = match self.job {
            Some(job) => job as u8,
            None => 0,
        };
        [state, job, error, progress]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_round_trips() {
        for status in [
            Status::IDLE,
            Status {
                state: State::Busy { progress: 42 },
                job: Some(Job::Save),
            },
            Status {
                state: State::Failed(Error::Rejected),
                job: Some(Job::Apply),
            },
            Status {
                state: State::Done,
                job: Some(Job::Apply),
            },
        ] {
            assert_eq!(Status::decode(status.encode()), Some(status));
        }
        // Bit 7 marks every state byte, so 0x00 noise never decodes.
        assert_eq!(Status::decode([0, 0, 0, 0]), None);
        assert_eq!(Status::decode([FW_STATE_FAILED, 1, 0, 0]), None);
    }
}
