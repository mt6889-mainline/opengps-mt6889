# OpenGPS for MT6885

A native Rust GPS L1 C/A and L5 receiver for the OPPO Reno5 Pro on Linux. It
loads the phone's GPS DSP, tracks satellites and computes a position locally.
Phonewave's `dmail` serves Denial Settings over D-Bus and GeoClue over NMEA.
The runtime has no Android, Python, NumPy, gpsd or network dependency.

## Supported configuration

- OPPO Reno5 Pro MT6889 with `oppo,cph2201` and `mediatek,mt6885` in the device tree.
- MT6885 GPSDL L1 at `/dev/gpsdl0`, 26 MHz co-clock on buffer 2, ioctl 11 returning `0x21`.
- The owner's MT6885 E1 L1 image and a reasonably accurate system clock.
- Phonewave with the OpenGPS client in `services/modem/dmail/src/opengps.rs`.
  When the phone boots its own copy of dmail, update that copy too.

This implementation starts cold. It doesn't request network assistance or
save a last position. Leave the phone stationary with an open view of the
sky. Indoor reception can show satellites for minutes without a usable fix.
Other constellations, speed, heading and calibrated accuracy estimates
are outside the current receiver's capabilities.

## Build and install

Run the tests in this directory. An Arch Linux ARM build uses the checked-in
Cargo lockfile and the package recipe in `arch/`. The recipe also runs the tests.

```sh
cargo test --locked
cargo build --locked --release
(cd arch && makepkg -s)
sudo pacman -U arch/opengps-mt6885-0.3.2-1-aarch64.pkg.tar.zst
```

Supply the stock library from this phone as a local file. The extractor
reads it as data, verifies the exact image by header and SHA-256, and
refuses to overwrite an existing file. No firmware is distributed here.

```sh
sudo install -d -m700 /var/lib/opengps-mt6885
sudo /usr/lib/opengps-mt6885/opengps-mt6885 --extract /path/to/libmnl.so \
    /var/lib/opengps-mt6885/mt6885-l1-e1.bin
sudo systemctl enable --now opengps-mt6885.socket
```

### Optional L5 tracking

For dual-band reception, install the matching E1 image alongside the L1
image and use a kernel with `/dev/gpsdl1`. The next session will use both
receivers. Remove the L5 image between sessions to return to L1 alone.

```sh
sudo /usr/lib/opengps-mt6885/opengps-mt6885 --extract-l5 /path/to/libmnl.so \
    /var/lib/opengps-mt6885/mt6885-l5-e1.bin
```

An updated dmail requests both signal tables and counts each satellite
once. The receiver schedules both bands against a shared millisecond tick
and compares code timing for observations up to two milliseconds apart.
The position solver still uses only L1. If L5 cannot start, the service closes
both links and reopens L1. Use `--test-dual 180` to test both links
without automatic fallback.

### Service selection

Phonewave selects the receiver in
`devices/cph2201/boot/tail/dmail/device.toml`. Keep the existing modem
sections. An override at `/etc/dmail/device.toml` replaces the entire file.

```toml
[opengps]
socket = "/run/opengps-mt6885/location.sock"
```

Install the compatible dmail binary together with this profile. Older
versions reject the new section. Reboot with the updated Phonewave
image, or restart an updated dmail once the phone is idle and clear of
calls. Restarting dmail temporarily interrupts cellular service. GeoClue
uses the existing dmail NMEA socket configured by Phonewave. The package
disables competing IP and modem location sources. It leaves the user's
Wi-Fi location setting alone.

## Verify reception

Open Location in Denial Settings. Read only state and satellite counts
when sharing diagnostics. The Position property and NMEA sentences
contain precise location data.

```sh
for field in State SatellitesTracked SatellitesUsed; do
    busctl get-property org.dmail /org/dmail org.dmail.Location1 "$field"
done
journalctl -b -u opengps-mt6885.service -o cat
```

| State | Meaning |
| --- | --- |
| `off` | A receiver is available and no client is using it. |
| `searching` | The receiver is acquiring signals or waiting for a consistent position. |
| `fixed` | dmail has a current GPS solution. |
| `unavailable` | Check the running dmail build, firmware, kernel device and service journal. |

For a standalone diagnostic, close all location clients and wait for
`off`. Run `sudo /usr/lib/opengps-mt6885/opengps-mt6885 --test 180`.
It prints counts only. Avoid opening a GPSDL device in another tool during
reception. Closing a second descriptor can stop the running receiver.

## How it works

1. [GPSDL](src/gpsdl.rs) locks the runtime directory, checks for other
   owners and guards blocking operations with timeouts. The driver lacks a
   poll callback. [Framing](src/protocol.rs) verifies the image, sends FE08
   and 50 L1 or 28 L5 FE0C transfers, and checks every acknowledgement.
2. [The engine](src/engine.rs) processes FE42 temperature, FE29 ranging,
   FE2B navigation and FE2C clock reports. It rotates search slots across
   GPS PRNs 1–32 while preserving acquisitions. [Navigation](src/nav.rs)
   requires matching, healthy broadcasts from two separate transmissions.
3. [The solver](src/solve.rs) uses at least four synchronized satellites,
   satellite clock corrections and Earth rotation. It rejects poor geometry,
   excessive residuals and implausible heights. Three consistent epochs are
   required before a fix is published. HDOP is dimensionless.
4. [The service](src/main.rs) sends reports to dmail and returns the DSP to
   reset before closing GPSDL. dmail shares the receiver across subscribers.
   The last disconnect releases the hardware. Only aggregate health counts
   go to the receiver journal.

See [the wire format](PROTOCOL.md) for the private interface. The synthetic
Greenwich fixture tests the entire path from broadcast data to a fix and
subsequent signal loss. To regenerate it, run
`python3 tests/native_vectors.py ../opengps-mtk` with NumPy installed.

## Credits and license

This is a Rust rewrite of the MT6885 work in the local `mt6885/native`
branch of Pasquale Minervini's OpenGPS MTK project. Its framing, GPS
navigation model and synthetic constellation informed this implementation.
The receiver and tests are licensed under [GPL-2.0-or-later](LICENSE).
