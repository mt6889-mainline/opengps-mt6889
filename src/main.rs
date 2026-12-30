// SPDX-License-Identifier: GPL-2.0-or-later
use opengps_mt6885::{engine, gpsdl, nav, protocol};
use protocol::{Band, Transport, invalid};
use std::{
    env,
    fs::{self, OpenOptions},
    io::{self, ErrorKind, Write},
    os::fd::FromRawFd,
    os::unix::{
        fs::OpenOptionsExt,
        net::{UnixListener, UnixStream},
    },
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
const IMAGE: &str = "/var/lib/opengps-mt6885/mt6885-l1-e1.bin";

fn accept() -> io::Result<UnixStream> {
    if env::var("LISTEN_FDS").as_deref() != Ok("1")
        || env::var("LISTEN_PID").ok() != Some(std::process::id().to_string())
        || unsafe { libc::fcntl(3, libc::F_GETFD) } < 0
    {
        return Err(invalid("expected one systemd listener"));
    }
    // systemd assigns the first listening descriptor to fd 3.
    let listener = unsafe { UnixListener::from_raw_fd(3) };
    let (stream, _) = listener.accept()?;
    stream.set_write_timeout(Some(Duration::from_millis(250)))?;
    Ok(stream)
}
fn gps_time() -> io::Result<f64> {
    Ok(SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|_| invalid("invalid system clock"))?
        .as_secs_f64()
        - nav::UNIX_OFFSET)
}
fn run(mut client: Option<UnixStream>, duration: Option<Duration>) -> io::Result<()> {
    let bytes = fs::read(IMAGE)?;
    let image = Band::L1.firmware(&bytes)?;
    let mut link = gpsdl::Link::open()?;
    protocol::configure(&mut link, Band::L1, false, &image[8..])?;
    protocol::boot(&mut link, &image[8..])?;
    link.running = true;
    let mut engine = engine::Engine::default();
    let start = Instant::now();
    let mut last = start;
    while !gpsdl::stopping() && duration.is_none_or(|limit| start.elapsed() < limit) {
        if last.elapsed() > Duration::from_secs(5) {
            return Err(invalid("L1 epoch stalled"));
        }
        let (kind, mut payload) = match link.receive() {
            Err(_) if gpsdl::stopping() => break,
            other => other?,
        };
        for byte in &mut payload {
            *byte = (*byte ^ 0xca).rotate_right(3);
        }
        let now = gps_time()?;
        if let Some(packet) = engine.feed(&mut link, kind, &payload, now)? {
            last = Instant::now();
            if engine.epochs % 30 == 0 {
                engine.report(now);
            }
            if let Some(s) = client.as_mut() {
                match s.write_all(&packet) {
                    Err(e)
                        if matches!(
                            e.kind(),
                            ErrorKind::BrokenPipe | ErrorKind::ConnectionReset
                        ) =>
                    {
                        break;
                    }
                    result => result?,
                }
            }
        }
    }
    engine.report(gps_time()?);
    link.reset()
}
fn main() -> io::Result<()> {
    let args: Vec<_> = env::args().skip(1).collect();
    match args.as_slice() {
        [cmd] if cmd == "--socket" => run(Some(accept()?), None),
        [cmd, n] if cmd == "--test" => {
            let seconds = n
                .parse::<u64>()
                .ok()
                .filter(|s| (5..=3600).contains(s))
                .ok_or_else(|| invalid("expected 5 to 3600 seconds"))?;
            run(None, Some(Duration::from_secs(seconds)))
        }
        [cmd, source, dest] if cmd == "--extract" || cmd == "--extract-l5" => {
            let library = fs::read(source)?;
            let band = if cmd == "--extract-l5" {
                Band::L5
            } else {
                Band::L1
            };
            let image = band.firmware(&library)?;
            OpenOptions::new()
                .create_new(true)
                .write(true)
                .mode(0o600)
                .open(dest)?
                .write_all(image)
        }
        _ => Err(invalid(
            "expected --socket, --test SECONDS or --extract[-l5] LIBRARY OUTPUT",
        )),
    }
}
