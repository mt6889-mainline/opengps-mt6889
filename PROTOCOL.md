# OpenGPS to dmail

systemd owns `/run/opengps-mt6885/location.sock`, a root-only Unix stream
socket. dmail connects on the first location request. The receiver accepts
one connection and sends one 108-byte little-endian record per GPS epoch.
There is no request payload. Readers must assemble complete records across
short reads. EOF ends a session. A blocked writer times out after 250 ms.

| Byte offset | Type | Meaning |
| --- | --- | --- |
| 0 | 4 bytes | ASCII `OGP1` |
| 4 | i64 | UTC Unix milliseconds, zero while searching |
| 12 | f64 | Latitude in degrees |
| 20 | f64 | Longitude in degrees |
| 28 | f64 | Height above the WGS 84 ellipsoid in metres |
| 36 | f64 | Horizontal dilution of precision |
| 44 | 32 pairs of bytes | GPS PRNs 1 through 32, in order |

Each pair contains C/N0 in dB-Hz and flags. Bit 0 indicates tracking, bit
1 indicates use in the current solution, and bit 2 indicates confirmed
orbit data. All remaining bits are zero. A used satellite must have all
three flags. During acquisition, the time and floating-point fields are
zero, no satellite has bit 1 set and tracking information remains live.

The dmail receiver rejects stale, malformed and out-of-range fixes. It
publishes unknown accuracies as NaN on `org.dmail.Location1` and generates
GGA and RMC only for valid fixes on `/run/dmail/nmea.sock`. The latter is a
separate, group-restricted socket for GeoClue. Neither socket is a log.
