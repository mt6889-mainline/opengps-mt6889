// SPDX-License-Identifier: GPL-2.0-or-later
use opengps_mt6885::{engine, gpsdl, nav, protocol};
use protocol::{Band, Transport, invalid};
use std::{
    env,
    fs::{self, OpenOptions},
    io::{self, ErrorKind, Read, Write},
    os::fd::FromRawFd,
    os::unix::{
        fs::OpenOptionsExt,
        net::{UnixListener, UnixStream},
    },
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
const L5_IMAGE: &str = "/var/lib/opengps-mt6885/mt6885-l5-e1.bin";
const IMAGE: &str = "/var/lib/opengps-mt6885/mt6885-l1-e1.bin";

struct Client {
    stream: UnixStream,
    extended: bool,
}
impl Client {
    fn negotiate(mut stream: UnixStream) -> io::Result<Self> {
        stream.set_write_timeout(Some(Duration::from_millis(250)))?;
        stream.set_read_timeout(Some(Duration::from_millis(100)))?;
        // Legacy readers wait for the first report without sending a request.
        let mut byte = [0];
        let extended = match stream.read_exact(&mut byte) {
            Ok(()) if byte == [2] => true,
            Ok(()) => return Err(invalid("unsupported report version")),
            Err(e) if matches!(e.kind(), ErrorKind::TimedOut | ErrorKind::WouldBlock) => false,
            Err(e) => return Err(e),
        };
        Ok(Self { stream, extended })
    }
    fn send(&mut self, mut packet: [u8; engine::V2_SIZE]) -> io::Result<()> {
        if self.extended {
            return self.stream.write_all(&packet);
        }
        packet[..4].copy_from_slice(b"OGP1");
        self.stream.write_all(&packet[..engine::V1_SIZE])
    }
}
fn accept() -> io::Result<Client> {
    if env::var("LISTEN_FDS").as_deref() != Ok("1")
        || env::var("LISTEN_PID").ok() != Some(std::process::id().to_string())
        || unsafe { libc::fcntl(3, libc::F_GETFD) } < 0
    {
        return Err(invalid("expected one systemd listener"));
    }
    // systemd assigns the first listening descriptor to fd 3.
    let listener = unsafe { UnixListener::from_raw_fd(3) };
    let (stream, _) = listener.accept()?;
    Client::negotiate(stream)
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
        if engine.feed(band, kind, &payload, now)? {
            return Ok(now);
        }
    }
    Err(invalid("GPS epoch stalled"))
}

fn session(
    client: &mut Option<Client>,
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
        engine.schedule(&mut link, l5.as_mut(), now)?;
        let packet = engine.epoch(now);
        if engine.epochs().is_multiple_of(30) {
            engine.report(now);
        }
        if let Some(s) = client.as_mut() {
            match s.send(packet) {
                Err(e)
                    if matches!(e.kind(), ErrorKind::BrokenPipe | ErrorKind::ConnectionReset) =>
                {
                    break;
                }
                // Do not retry a partially written report on a new session.
                Err(e) => {
                    client.take();
                    return Err(e);
                }
                Ok(()) => (),
            }
        }
    }
    engine.report(gps_time()?);
    if let Some(l) = &mut l5 {
        l.reset()?;
    }
    link.reset()
}

fn run(mut client: Option<Client>, duration: Option<Duration>, dual: bool) -> io::Result<()> {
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

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn old_and_new_clients() {
        for extended in [false, true] {
            let (rx, mut tx) = UnixStream::pair().unwrap();
            if extended {
                tx.write_all(&[2]).unwrap();
            }
            let mut client = Client::negotiate(rx).unwrap();
            let mut packet = [0u8; engine::V2_SIZE];
            packet[..4].copy_from_slice(b"OGP2");
            packet[108] = 30;
            client.send(packet).unwrap();
            client.send(packet).unwrap();
            drop(client);
            let mut data = vec![];
            tx.read_to_end(&mut data).unwrap();
            let n = if extended { 172 } else { 108 };
            assert_eq!(data.len(), 2 * n);
            for chunk in data.chunks_exact(n) {
                assert_eq!(&chunk[..4], if extended { b"OGP2" } else { b"OGP1" });
                if extended {
                    assert_eq!(chunk[108], 30);
                }
            }
        }
    }
}
