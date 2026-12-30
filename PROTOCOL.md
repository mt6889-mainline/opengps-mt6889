# OpenGPS to dmail

systemd owns `/run/opengps-mt6885/location.sock`, a root-only Unix stream
socket. dmail connects on the first location request. The receiver accepts
one connection. A client that wants L5 sends a single byte with value 2
immediately after connecting. If no request arrives within 100 ms the
receiver sends the original 108-byte OGP1 records. Older receivers ignore
the byte and always send OGP1. Read the magic to determine the size.

Each little-endian record represents one L1 epoch. An OGP2 record is 172
bytes long, even while running L1 alone. Readers assemble records across
short reads. EOF ends a session. A blocked writer times out after 250 ms.

| Byte offset | Type | Meaning |
| --- | --- | --- |
| 0 | 4 bytes | ASCII `OGP1` or `OGP2` |
| 4 | i64 | UTC Unix milliseconds, zero while searching |
| 12 | f64 | Latitude in degrees |
| 20 | f64 | Longitude in degrees |
| 28 | f64 | Height above the WGS 84 ellipsoid in metres |
| 36 | f64 | Horizontal dilution of precision |
| 44 | 32 pairs of bytes | GPS L1 C/A, PRNs 1 through 32 in order |
| 108 | 32 pairs of bytes | GPS L5 in the same order, OGP2 only |

Each pair contains C/N0 in dB-Hz and flags. Bit 0 indicates tracking, bit
1 indicates use in the current solution, and bit 2 indicates confirmed
orbit data. All remaining bits are zero. A used satellite must have all
three flags. During acquisition, the time and floating-point fields are
zero, no satellite has bit 1 set and tracking information remains live.

A satellite with two signals counts once. Each signal reports its own
tracking and usage flags. An L5 lock can share the satellite's L1 orbit
without contributing to the solution. Missing epochs produce empty entries.

The dmail receiver rejects stale, malformed and out-of-range fixes. It
publishes unknown accuracies as NaN on `org.dmail.Location1` and generates
GGA and RMC only for valid fixes on `/run/dmail/nmea.sock`. The latter is a
separate, group-restricted socket for GeoClue. Neither socket is a log.
