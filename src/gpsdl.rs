// SPDX-License-Identifier: GPL-2.0-or-later
//! Single-owner GPSDL transport. The kernel exposes interruptible blocking
//! operations but no poll callback. This executable is single-threaded.
use crate::protocol::{self, Decoder, Transport, invalid};
use std::{
    ffi::CStr,
    fs::{self, File, OpenOptions},
    io::{self, Error, ErrorKind},
    os::{fd::AsRawFd, unix::fs::OpenOptionsExt},
    path::Path,
    sync::atomic::{AtomicBool, Ordering},
    time::Duration,
};

static STOP: AtomicBool = AtomicBool::new(false);
pub fn stopping() -> bool {
    STOP.load(Ordering::Relaxed)
}
extern "C" fn signal(sig: libc::c_int) {
    if sig != libc::SIGALRM {
        STOP.store(true, Ordering::Relaxed);
    }
}
fn signals() -> io::Result<()> {
    unsafe {
        let mut act: libc::sigaction = std::mem::zeroed();
        act.sa_sigaction = signal as *const () as usize;
        libc::sigemptyset(&mut act.sa_mask);
        for sig in [libc::SIGTERM, libc::SIGINT, libc::SIGALRM] {
            if libc::sigaction(sig, &act, std::ptr::null_mut()) < 0 {
                return Err(Error::last_os_error());
            }
        }
    }
    Ok(())
}
fn bounded<T>(seconds: u32, operation: impl FnOnce() -> io::Result<T>) -> io::Result<T> {
    unsafe {
        libc::alarm(seconds);
    }
    let result = operation();
    unsafe {
        libc::alarm(0);
    }
    match result {
        Err(e) if e.kind() == ErrorKind::Interrupted && !stopping() => {
            Err(ErrorKind::TimedOut.into())
        }
        r => r,
    }
}
fn idle() -> io::Result<()> {
    // A second open followed by close can power off the original owner.
    for dir in fs::read_dir("/proc")? {
        let dir = dir?;
        if !dir
            .file_name()
            .as_encoded_bytes()
            .iter()
            .all(u8::is_ascii_digit)
        {
            continue;
        }
        let fds = match fs::read_dir(dir.path().join("fd")) {
            Err(e) if e.kind() == ErrorKind::NotFound => continue,
            other => other?,
        };
        for fd in fds {
            match fs::read_link(fd?.path()) {
                Ok(path)
                    if path == Path::new("/dev/gpsdl0") || path == Path::new("/dev/gpsdl1") =>
                {
                    return Err(invalid("GPS device in use"));
                }
                Err(e)
                    if e.kind() != ErrorKind::NotFound && e.raw_os_error() != Some(libc::ESRCH) =>
                {
                    return Err(e);
                }
                _ => (),
            }
        }
    }
    Ok(())
}
pub struct Link {
    device: File,
    _lock: File,
    decoder: Decoder,
    pub running: bool,
}
impl Link {
    pub fn open(dual: bool) -> io::Result<(Self, Option<Self>)> {
        let dt = fs::read("/proc/device-tree/compatible")?;
        for name in [b"oppo,cph2201".as_slice(), b"mediatek,mt6885"] {
            if !dt.split(|&b| b == 0).any(|c| c == name) {
                return Err(invalid("unsupported board RF configuration"));
            }
        }
        let dir = "/run/opengps-mt6885";
        fs::create_dir_all(dir)?;
        let lock = OpenOptions::new()
            .read(true)
            .custom_flags(libc::O_DIRECTORY | libc::O_NOFOLLOW)
            .open(dir)?;
        lock.try_lock().map_err(Error::from)?;
        idle()?;
        signals()?;
        // Both descriptors share the same open file description for the lock.
        let l1 = Self::open_device(lock, c"/dev/gpsdl0")?;
        let l5 = if dual {
            Some(Self::open_device(l1._lock.try_clone()?, c"/dev/gpsdl1")?)
        } else {
            None
        };
        Ok((l1, l5))
    }
    fn open_device(lock: File, path: &CStr) -> io::Result<Self> {
        let device = bounded(4, || {
            // Avoid automatic EINTR retries in File::open.
            let fd = unsafe {
                libc::open(
                    path.as_ptr(),
                    libc::O_RDWR | libc::O_NOFOLLOW | libc::O_CLOEXEC,
                )
            };
            if fd < 0 {
                return Err(Error::last_os_error());
            }
            use std::os::fd::FromRawFd;
            Ok(unsafe { File::from_raw_fd(fd) })
        })?;
        if unsafe { libc::ioctl(device.as_raw_fd(), 11, 0) } != 0x21 {
            return Err(invalid("unexpected GPS co-clock"));
        }
        Ok(Self {
            device,
            _lock: lock,
            decoder: Decoder::default(),
            running: false,
        })
    }
    pub fn reset(&mut self) -> io::Result<()> {
        self.running = false;
        self.send(0xfe05, &[4, 0])?;
        std::thread::sleep(Duration::from_millis(150));
        Ok(())
    }
}
impl Drop for Link {
    fn drop(&mut self) {
        if self.running {
            let _ = self.reset();
        }
    }
}
impl Transport for Link {
    fn send(&mut self, kind: u16, payload: &[u8]) -> io::Result<()> {
        let data = protocol::encode(kind, payload)?;
        bounded(1, || {
            let n =
                unsafe { libc::write(self.device.as_raw_fd(), data.as_ptr().cast(), data.len()) };
            if n < 0 {
                return Err(Error::last_os_error());
            }
            if n as usize != data.len() {
                return Err(invalid("short GPSDL write"));
            }
            Ok(())
        })
    }
    fn receive(&mut self) -> io::Result<(u16, Vec<u8>)> {
        if let Some(frame) = self.decoder.frames.pop_front() {
            return Ok(frame);
        }
        bounded(if self.running { 3 } else { 2 }, || {
            let mut buf = [0u8; 2048];
            loop {
                let n = unsafe {
                    libc::read(self.device.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len())
                };
                if n < 0 {
                    return Err(Error::last_os_error());
                }
                if n == 0 {
                    return Err(ErrorKind::UnexpectedEof.into());
                }
                self.decoder.feed(&buf[..n as usize])?;
                if let Some(frame) = self.decoder.frames.pop_front() {
                    return Ok(frame);
                }
            }
        })
    }
}
