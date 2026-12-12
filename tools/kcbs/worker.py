# SPDX-License-Identifier: GPL-3.0-or-later
"""KCBS receiver helper. Fixed-size binary stdin/stdout, no radio text is executed."""
import binascii
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SAMPLES = 19200


def crc_ok(block):
    return (binascii.crc_hqx(block[:-2], 0xffff) ^ 0xffff) == int.from_bytes(block[-2:], 'big')


def unpack(frame):
    if len(frame) != 728:
        return None
    packets = [frame[i:i+182] for i in range(0, 728, 182)]
    if not all(map(crc_ok, packets)):
        return None
    unit = b''.join(p[1:180] for p in packets)
    if not crc_ok(unit) or unit[0] != 64 or unit[1] not in (0, 16, 32):
        return None
    return unit


class Groups:
    def __init__(self):
        self.phase = None
        self.units = [None]*3

    def push(self, frame):
        unit = unpack(frame)
        if unit:
            phase = unit[1] >> 4
            if self.phase != phase:
                self.units = [None]*3
            self.phase = phase
        if self.phase is None:
            return None
        self.units[self.phase] = unit
        self.phase = (self.phase + 1) % 3
        if self.phase == 0:
            group, self.units = self.units, [None]*3
            return group
        return None


class Decoder:
    def __init__(self, directory):
        import numpy as np
        sys.path.insert(0, str(ROOT/'scripts'))
        import keyed_listen as api
        from group_text_keys import TextModel, solve_group, units_of
        self.np, self.api = np, api
        self.solve, self.units = solve_group, units_of
        self.model = TextModel.load(ROOT/'models/kcbs-text-keys-v1.npz')
        self.exe = ROOT/'EVS_dec.exe'
        self.directory = Path(directory)
        self.previous = self.context = None

    def hint(self, group):
        """First plaintext unit from a preliminary fit of the following group."""
        np = self.np
        if group[0] is None or sum(u is not None for u in group) < 2:
            return None
        tails = np.frombuffer(b''.join((u or bytes(716))[698:714] for u in group),
                              np.uint8).reshape(3, 16)
        fit = self.solve(tails, self.model, present=np.array([u is not None for u in group]))
        return int(self.units(tails ^ fit['ks'])[0, 0])

    def render(self, group, following):
        np = self.np
        valid = np.array([u is not None for u in group])
        silence = bytes(1 + 2*SAMPLES)
        if valid.sum() < 2:
            self.previous = self.context = None
            return silence
        du = np.frombuffer(b''.join(u or bytes(716) for u in group), np.uint8).reshape(3, 716)
        tails = du[:, 698:714]
        solution = self.solve(tails, self.model, present=valid, prev_unit=self.context,
                              next_unit=self.hint(following))
        key = solution['ks']
        self.context = int(self.units(tails ^ key)[2, -1]) if valid[2] else None
        if min(solution['column_margin'][:6]) < 5:
            self.context = self.previous = None
            return silence
        _, frames, keep, kind = self.api.keyed_timeline(
            [0], du[None], valid[None], key[None], [True])
        # One previous group warms up the speech decoder without retaining a recording.
        current = (frames, keep)
        if self.previous is not None:
            frames, keep = [np.concatenate(pair) for pair in zip(self.previous, current)]
        bitstream = self.directory/'speech.g192'
        raw = self.directory/'speech.pcm'
        self.api.write_g192(bitstream, frames, keep)
        try:
            result = subprocess.run([self.exe, '-q', '-no_delay_cmp', '16', bitstream, raw],
                                    capture_output=True, timeout=2, check=True)
            trace = [line.split(b',') for line in result.stderr.splitlines() if line.startswith(b'TRACE,')]
            if len(trace) != len(keep) or any(row[2:4] != [b'0', b'0']
                    for row, role in zip(trace[-60:], kind) if role == 1):
                self.previous = self.context = None
                return silence
            audio = np.fromfile(raw, '<i2').reshape(-1, 3, 6400)[-1]
            audio[~valid] = 0
            self.previous = current
            return bytes([int(valid.sum())]) + audio.tobytes()
        except (subprocess.SubprocessError, ValueError):
            self.previous = self.context = None
            return silence
        finally:
            bitstream.unlink(missing_ok=True)
            raw.unlink(missing_ok=True)


def main():
    with tempfile.TemporaryDirectory() as directory:
        decoder = Decoder(directory)
        groups = Groups()
        pending = None
        while True:
            frame = sys.stdin.buffer.read(728)
            if len(frame) != 728:
                return
            group = groups.push(frame)
            # Acknowledge every input, even before phase acquisition.
            reply = b'\xff'
            if group is not None:
                if pending is not None:
                    reply = decoder.render(pending, group)
                pending = group
            sys.stdout.buffer.write(reply)
            sys.stdout.buffer.flush()


if __name__ == '__main__':
    main()
