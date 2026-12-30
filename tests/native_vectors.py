# SPDX-License-Identifier: GPL-2.0-or-later
"""Regenerate the synthetic native receiver input from the reference model."""
from pathlib import Path

import sys

# Optional reference checkout for regeneration only. Rust tests are standalone.
sys.path.insert(0, str(Path(sys.argv[1]).resolve() / 'tests'))
import sim
from test_navmsg import fe2b, subframes


def main():
    nav = sim.constellation()
    frames = []
    for delay in range(3):
        t = sim.T0 + delay
        obs, _ = sim.measurements(nav, t)
        for m in obs:
            sv = m['sv']
            if delay == 0:
                words = subframes(nav['G'][sv][0], int(sim.T0 % 604800) - 60)
                for sid, w in enumerate(words, 1):
                    p = bytearray(fe2b(sv, w))
                    p[4] = sid
                    frames.append(f'nav {p.hex()}')
            p = bytearray(67)
            p[1:4] = bytes([sv, 1, m['cn0']])
            p[6] = m['state']
            chips = round(m['tx_chips'] * 65536)
            p[23:25] = m['z'].to_bytes(2, 'little')
            p[25] = m['sub']
            p[27:29] = (chips >> 16).to_bytes(2, 'little')
            p[29:31] = (chips & 65535).to_bytes(2, 'little')
            frames.append(f'{delay} {p.hex()}')
    target = Path(__file__).with_name('greenwich.txt')
    target.write_text('\n'.join(frames) + '\n')


if __name__ == '__main__':
    main()
