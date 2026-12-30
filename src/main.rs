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
const L5_IMAGE: &str = "/var/lib/opengps-mt6885/mt6885-l5-e1.bin";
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
fn read_epoch(engine: &mut engine::Engine, link: &mut gpsdl::Link, band: Band) -> io::Result<f64> {
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(4) && !gpsdl::stopping() {
        let (kind, mut payload) = link.receive()?;
        for byte in &mut payload {
            *byte = (*byte ^ 0xca).rotate_right(3);
        }
        let now = gps_time()?;
        if engine.feed(link, band, kind, &payload, now)? {
            return Ok(now);
        }
    }
    Err(invalid("GPS epoch stalled"))
}

fn session(
    client: &mut Option<UnixStream>,
    duration: Option<Duration>,
    image: &[u8],
    secondary: Option<&[u8]>,
) -> io::Result<()> {
    let (mut link, mut l5) = gpsdl::Link::open(secondary.is_some())?;
    protocol::configure(&mut link, Band::L1, secondary.is_some(), image)?;
    if let (Some(l), Some(data)) = (&mut l5, secondary) {
        protocol::configure(l, Band::L5, true, data)?;
    }
    protocol::boot(&mut link, image)?;
    link.running = true;
    if let (Some(l), Some(data)) = (&mut l5, secondary) {
        protocol::boot(l, data)?;
        l.running = true;
    }
    let mut engine = engine::Engine::default();
    let start = Instant::now();
    while !gpsdl::stopping() && duration.is_none_or(|limit| start.elapsed() < limit) {
        let now = read_epoch(&mut engine, &mut link, Band::L1)?;
        if let Some(l) = &mut l5 {
            for _ in 0..3 {
                if !engine.needs_l5() {
                    break;
                }
                read_epoch(&mut engine, l, Band::L5)?;
            }
            if engine.needs_l5() {
                return Err(invalid("L5 fell behind L1"));
            }
        }
        let packet = engine.epoch(now);
        if engine.epochs().is_multiple_of(30) {
            engine.report(now);
        }
        if let Some(s) = client.as_mut() {
            match s.write_all(&packet) {
                Err(e)
                    if matches!(e.kind(), ErrorKind::BrokenPipe | ErrorKind::ConnectionReset) =>
                {
                    break;
                }
                result => result?,
            }
        }
    }
    engine.report(gps_time()?);
    if let Some(l) = &mut l5 {
        l.reset()?;
    }
    link.reset()
}

fn run(mut client: Option<UnixStream>, duration: Option<Duration>, dual: bool) -> io::Result<()> {
    let bytes = fs::read(IMAGE)?;
    let image = &Band::L1.firmware(&bytes)?[8..];
    if dual {
        let result = fs::read(L5_IMAGE).and_then(|bytes| {
            let secondary = &Band::L5.firmware(&bytes)?[8..];
            session(&mut client, duration, image, Some(secondary))
        });
        match result {
            Err(_) if gpsdl::stopping() => return Ok(()),
            Err(e) if client.is_some() => eprintln!("L5 unavailable ({e}), restarting on L1"),
            other => return other,
        }
    }
    let result = session(&mut client, duration, image, None);
    if gpsdl::stopping() { Ok(()) } else { result }
}
fn main() -> io::Result<()> {
    let args: Vec<_> = env::args().skip(1).collect();
    match args.as_slice() {
        [cmd] if cmd == "--socket" => run(
            Some(accept()?),
            None,
            std::path::Path::new(L5_IMAGE).exists(),
        ),
        [cmd, n] if cmd == "--test" || cmd == "--test-dual" => {
            let seconds = n
                .parse::<u64>()
                .ok()
                .filter(|s| (5..=3600).contains(s))
                .ok_or_else(|| invalid("expected 5 to 3600 seconds"))?;
            run(
                None,
                Some(Duration::from_secs(seconds)),
                cmd == "--test-dual",
            )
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
            "expected --socket, --test[-dual] SECONDS or --extract[-l5] LIBRARY OUTPUT",
        )),
    }
}
