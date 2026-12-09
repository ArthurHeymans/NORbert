//! Boot defaults from the TF card: applied at power-on and on request, and
//! saved on request.
//!
//! A job advances a few sectors per main-loop pass so networking keeps
//! running, and each step's Port 0 traffic is one or more whole
//! transactions started only while Port 0 is idle.
//!
//! The card code is deep (embedded-sdmmc keeps 512-byte blocks on the
//! stack), so the phases are kept out of line: only the running one's
//! frame is on the stack, never all of them at once.

use core::ptr::read_volatile;

use embedded_sdmmc::{Mode, RawDirectory, RawFile, RawVolume, VolumeIdx};
use norbert_proto::boot::{MANIFEST_FILE, Manifest};
use norbert_proto::fw::{self, Error, Job as JobKind, State, Status};

use crate::mailbox::{Call, Mailbox};
use crate::p9::{MAX_RAM_CHUNK, Port0};
use crate::tf::{self, Volumes};

const SYS_DDR_STAT: *const u32 = 0x2000_0118 as *const u32;
const SECTOR: usize = 512;
/// Sectors moved per main-loop pass: a few milliseconds of work.
const SECTORS_PER_STEP: usize = 8;

/// An open card with its root directory.
struct Fs {
    vm: Volumes,
    root: RawDirectory,
}

impl Fs {
    #[inline(never)]
    fn open() -> Result<Self, Error> {
        let mut vm = tf::open()?;
        let root = Self::mount(&mut vm)?;
        Ok(Self { vm, root })
    }

    /// Open the first partition's root directory.
    #[inline(never)]
    fn mount(vm: &mut Volumes) -> Result<RawDirectory, Error> {
        let volume: RawVolume = vm
            .open_raw_volume(VolumeIdx(0))
            .map_err(|_| Error::Filesystem)?;
        vm.open_root_dir(volume).map_err(|_| Error::Filesystem)
    }

    // The filesystem calls are deep; keeping them out of line keeps their
    // frames off the callers'.
    #[inline(never)]
    fn open_file(&mut self, name: &str, mode: Mode, error: Error) -> Result<RawFile, Error> {
        self.vm
            .open_file_in_dir(self.root, name, mode)
            .map_err(|_| error)
    }

    /// Truncate `name` if it exists.
    #[inline(never)]
    fn empty_file(&mut self, name: &str) -> Result<(), Error> {
        match self
            .vm
            .open_file_in_dir(self.root, name, Mode::ReadWriteTruncate)
        {
            Ok(file) => self.vm.close_file(file).map_err(|_| Error::Filesystem),
            Err(embedded_sdmmc::Error::NotFound) => Ok(()),
            Err(_) => Err(Error::Filesystem),
        }
    }

    /// Read exactly `buf.len()` bytes.
    #[inline(never)]
    fn read_exact(&mut self, file: RawFile, buf: &mut [u8]) -> Result<(), Error> {
        let mut done = 0;
        while done < buf.len() {
            match self.vm.read(file, &mut buf[done..]) {
                Ok(0) | Err(embedded_sdmmc::Error::EndOfFile) => return Err(Error::Image),
                Ok(n) => done += n,
                Err(_) => return Err(Error::Card),
            }
        }
        Ok(())
    }
}

/// What a manifest asks for, copied out of the sector buffer.
#[derive(Clone, Copy)]
struct Plan {
    image_name: [u8; 12],
    image_offset: u32,
    image_size: u32,
    fill: Option<(u32, u8)>,
    start: bool,
}

impl Plan {
    fn new(manifest: &Manifest) -> Self {
        let mut image_name = [0u8; 12];
        let (image_offset, image_size) = match manifest.image() {
            Some(image) => {
                image_name[..image.name.len()].copy_from_slice(image.name.as_bytes());
                (image.offset, image.size)
            }
            None => (0, 0),
        };
        Self {
            image_name,
            image_offset,
            image_size,
            fill: manifest.fill(),
            start: manifest.start(),
        }
    }

    fn image_name(&self) -> &str {
        let len = self.image_name.iter().position(|&b| b == 0).unwrap_or(12);
        core::str::from_utf8(&self.image_name[..len]).unwrap_or("")
    }

    fn fill_byte(&self) -> u8 {
        self.fill.map_or(0xFF, |(_, byte)| byte)
    }

    fn total(&self) -> u32 {
        self.fill.map_or(0, |(size, _)| size) + self.image_size
    }
}

enum ApplyPhase {
    /// Fill DDR3 up to `.0`, then load the image.
    Fill(u32),
    /// `.0` image bytes are in DDR3.
    Load(u32),
}

struct Apply {
    fs: Fs,
    plan: Plan,
    image: Option<RawFile>,
    phase: ApplyPhase,
}

struct Save {
    fs: Fs,
    /// The call whose payload is the manifest to write last.
    manifest: Call,
    image: RawFile,
    offset: u32,
    size: u32,
    done: u32,
}

enum Job {
    Idle,
    /// Apply the card's defaults once DDR3 is up; quietly give up if there
    /// is no card or no manifest.
    PowerOn,
    /// Read the manifest, stop emulation and replay its requests.
    Configure {
        requested: bool,
    },
    Apply(Apply),
    Save(Save),
}

pub struct Runner {
    mailbox: Mailbox,
    port: Port0,
    job: Job,
    kind: JobKind,
    /// The manifest, then image sectors.
    buf: [u8; fw::MAX_PAYLOAD],
    ddr_deadline: u64,
    /// When the current job started, for the log.
    started: u64,
}

impl Runner {
    /// A runner for a `static`, so it is never built on the stack.
    pub const fn new() -> Self {
        Self {
            mailbox: Mailbox,
            port: Port0::new(),
            job: Job::PowerOn,
            kind: JobKind::Apply,
            buf: [0; fw::MAX_PAYLOAD],
            ddr_deadline: 0,
            started: 0,
        }
    }

    /// Begin the power-on apply.
    pub fn start(&mut self, clk_hz: u32) {
        // Hosts see the power-on apply like a requested one, and cannot
        // queue another job until it is over.
        self.mailbox.report(Status {
            state: State::Busy { progress: 0 },
            job: Some(JobKind::Apply),
        });
        self.port.set_clock(clk_hz);
        self.started = crate::cycles();
        self.ddr_deadline = self.started + 2 * u64::from(clk_hz);
    }

    /// Advance the current job, or take the next call. Not inlined, so the
    /// card and filesystem frames never stack on top of the network's.
    #[inline(never)]
    pub fn poll(&mut self) {
        if let Job::Idle = self.job {
            if let Some(call) = self.mailbox.pending() {
                self.begin(call);
            }
            return;
        }
        // A WebSocket client part-way through a request keeps Port 0 busy.
        if !Port0::idle() {
            return;
        }
        if let Err(error) = self.step() {
            self.finish(Err(error));
        }
    }

    fn begin(&mut self, call: Call) {
        let Some(kind) = JobKind::from_u8(call.job) else {
            self.mailbox.take(Status {
                state: State::Failed(Error::BadJob),
                job: None,
            });
            return;
        };
        self.kind = kind;
        self.started = crate::cycles();
        self.mailbox.take(Status {
            state: State::Busy { progress: 0 },
            job: Some(kind),
        });
        uprintln!("[BOOT] {} requested", kind.name());
        self.job = match kind {
            JobKind::Apply => Job::Configure { requested: true },
            JobKind::Save => {
                if let Err(error) = self.begin_save(call) {
                    self.finish(Err(error));
                }
                return;
            }
        };
    }

    fn step(&mut self) -> Result<(), Error> {
        match &mut self.job {
            Job::Idle => Ok(()),
            Job::PowerOn => {
                if unsafe { read_volatile(SYS_DDR_STAT) } & 1 == 0 {
                    if crate::cycles() > self.ddr_deadline {
                        return Err(Error::Ddr);
                    }
                    return Ok(());
                }
                self.job = Job::Configure { requested: false };
                Ok(())
            }
            &mut Job::Configure { requested } => match self.configure() {
                Ok(()) => Ok(()),
                Err(Error::NoCard | Error::NoManifest) if !requested => {
                    uprintln!("[BOOT] no card or no {}; nothing to apply", MANIFEST_FILE);
                    self.job = Job::Idle;
                    self.mailbox.report(Status::IDLE);
                    Ok(())
                }
                Err(error) => Err(error),
            },
            Job::Apply(_) => self.step_apply(),
            Job::Save(_) => self.step_save(),
        }
    }

    #[inline(never)]
    fn configure(&mut self) -> Result<(), Error> {
        let mut fs = Fs::open()?;
        let file = fs.open_file(MANIFEST_FILE, Mode::ReadOnly, Error::NoManifest)?;
        let len = fs.vm.read(file, &mut self.buf).map_err(|_| Error::Card)?;
        let _ = fs.vm.close_file(file);
        // A save empties the manifest first; see `begin_save`.
        if len == 0 {
            return Err(Error::NoManifest);
        }
        let manifest = Manifest::parse(&self.buf[..len]).map_err(|_| Error::BadManifest)?;
        let plan = Plan::new(&manifest);
        self.port.transaction(|tx| {
            tx.stop()?;
            for request in manifest.requests() {
                let request = request.map_err(|_| Error::BadManifest)?;
                tx.request(request.bytes, request.expect)?;
            }
            Ok(())
        })?;
        let image = match plan.image_size {
            0 => None,
            size => {
                let file = fs.open_file(plan.image_name(), Mode::ReadOnly, Error::Image)?;
                if fs.vm.file_length(file).map_err(|_| Error::Card)? < size {
                    return Err(Error::Image);
                }
                Some(file)
            }
        };
        uprintln!(
            "[BOOT] {}: {} bytes of {} at {:#x}",
            MANIFEST_FILE,
            plan.image_size,
            plan.image_name(),
            plan.image_offset
        );
        self.job = Job::Apply(Apply {
            fs,
            plan,
            image,
            phase: ApplyPhase::Fill(0),
        });
        Ok(())
    }

    #[inline(never)]
    fn step_apply(&mut self) -> Result<(), Error> {
        let Job::Apply(apply) = &mut self.job else {
            return Ok(());
        };
        let plan = apply.plan;
        let fill_size = plan.fill.map_or(0, |(size, _)| size);
        let done = match apply.phase {
            ApplyPhase::Fill(pos) if pos < fill_size => {
                // The image overwrites its own range, so skip it.
                let image =
                    plan.image_offset..plan.image_offset + plan.image_size.next_multiple_of(8);
                let pos = if image.contains(&pos) {
                    image.end.min(fill_size)
                } else {
                    pos
                };
                let end = if pos < image.start {
                    image.start.min(fill_size)
                } else {
                    fill_size
                };
                let len = (end - pos).min(MAX_RAM_CHUNK as u32);
                if len != 0 {
                    self.port
                        .transaction(|tx| tx.ram_fill(pos, len as usize, plan.fill_byte()))?;
                }
                apply.phase = ApplyPhase::Fill(pos + len);
                pos + len
            }
            ApplyPhase::Fill(_) => {
                apply.phase = ApplyPhase::Load(0);
                fill_size
            }
            ApplyPhase::Load(pos) if pos < plan.image_size => {
                let file = apply.image.ok_or(Error::Image)?;
                let mut pos = pos;
                for _ in 0..SECTORS_PER_STEP {
                    if pos >= plan.image_size {
                        break;
                    }
                    let len = (plan.image_size - pos).min(SECTOR as u32) as usize;
                    let chunk = &mut self.buf[..len.next_multiple_of(8)];
                    apply.fs.read_exact(file, &mut chunk[..len])?;
                    chunk[len..].fill(plan.fill_byte());
                    self.port
                        .transaction(|tx| tx.ram_write(plan.image_offset + pos, chunk))?;
                    pos += len as u32;
                }
                apply.phase = ApplyPhase::Load(pos);
                fill_size + pos
            }
            ApplyPhase::Load(_) => {
                if plan.start {
                    self.port.transaction(|tx| tx.start())?;
                }
                uprintln!(
                    "[BOOT] applied{}",
                    if plan.start {
                        ", emulation started"
                    } else {
                        ""
                    }
                );
                self.finish(Ok(()));
                return Ok(());
            }
        };
        self.progress(done, plan.total());
        Ok(())
    }

    #[inline(never)]
    fn begin_save(&mut self, call: Call) -> Result<(), Error> {
        let payload = self.mailbox.payload(call, &mut self.buf);
        let manifest = Manifest::parse(payload).map_err(|_| Error::BadManifest)?;
        let image = manifest.image().ok_or(Error::BadManifest)?;
        let plan = Plan::new(&manifest);
        let mut fs = Fs::open()?;
        // An empty manifest boots nothing, so empty it first: a power cut
        // mid-save then leaves emulation stopped, not half loaded. Truncating
        // frees its clusters; embedded-sdmmc's delete would leak them.
        fs.empty_file(MANIFEST_FILE)?;
        let file = fs.open_file(
            plan.image_name(),
            Mode::ReadWriteCreateOrTruncate,
            Error::Filesystem,
        )?;
        self.job = Job::Save(Save {
            fs,
            manifest: call,
            image: file,
            offset: image.offset,
            size: image.size,
            done: 0,
        });
        Ok(())
    }

    #[inline(never)]
    fn step_save(&mut self) -> Result<(), Error> {
        let Job::Save(save) = &mut self.job else {
            return Ok(());
        };
        if save.done == 0 {
            // RAMREAD needs emulation stopped.
            self.port.transaction(|tx| tx.stop())?;
        }
        for _ in 0..SECTORS_PER_STEP {
            if save.done >= save.size {
                break;
            }
            let len = (save.size - save.done).min(SECTOR as u32) as usize;
            let chunk = &mut self.buf[..len.next_multiple_of(8)];
            self.port
                .transaction(|tx| tx.ram_read(save.offset + save.done, chunk))?;
            save.fs
                .vm
                .write(save.image, &chunk[..len])
                .map_err(|_| Error::Card)?;
            save.done += len as u32;
        }
        let (done, size) = (save.done, save.size);
        if done < size {
            self.progress(done, size);
            return Ok(());
        }
        save.fs.vm.close_file(save.image).map_err(|_| Error::Card)?;
        // The mailbox refuses new calls while this job runs, so the payload
        // is still the manifest that started it.
        let manifest = self.mailbox.payload(save.manifest, &mut self.buf);
        let file = save.fs.open_file(
            MANIFEST_FILE,
            Mode::ReadWriteCreateOrTruncate,
            Error::Filesystem,
        )?;
        save.fs.vm.write(file, manifest).map_err(|_| Error::Card)?;
        save.fs.vm.close_file(file).map_err(|_| Error::Card)?;
        uprintln!("[BOOT] saved {} bytes", size);
        self.finish(Ok(()));
        Ok(())
    }

    fn progress(&self, done: u32, total: u32) {
        let progress = (u64::from(done) * 100 / u64::from(total.max(1))).min(99) as u8;
        self.mailbox.report(Status {
            state: State::Busy { progress },
            job: Some(self.kind),
        });
    }

    fn finish(&mut self, result: Result<(), Error>) {
        // Closing records the clusters a failed save already allocated.
        if let (Err(_), Job::Save(save)) = (&result, &mut self.job) {
            let _ = save.fs.vm.close_file(save.image);
        }
        let ms = (crate::cycles() - self.started) * 1000 / u64::from(crate::clk_hz().max(1));
        let state = match result {
            Ok(()) => {
                uprintln!("[BOOT] {} took {} ms", self.kind.name(), ms);
                State::Done
            }
            Err(error) => {
                uprintln!("[BOOT] {} failed: {}", self.kind.name(), error.message());
                State::Failed(error)
            }
        };
        self.mailbox.report(Status {
            state,
            job: Some(self.kind),
        });
        self.job = Job::Idle;
    }
}
