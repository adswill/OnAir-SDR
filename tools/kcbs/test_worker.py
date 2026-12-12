# SPDX-License-Identifier: GPL-3.0-or-later
"""Synthetic transport tests. No external decoder or numpy needed."""
import binascii
import importlib.util
import unittest

from worker import Groups, unpack


def protected(data):
    return data + (binascii.crc_hqx(data, 65535) ^ 65535).to_bytes(2, 'big')


def frame(phase, corrupt=False):
    unit = protected(bytes([64, phase << 4]) + bytes(712))
    if corrupt:
        unit = unit[:-1] + bytes([unit[-1] ^ 1])
    return b''.join(protected(bytes([header]) + unit[i*179:(i+1)*179])
                    for i, header in enumerate([128, 1, 2, 67]))


class Transport(unittest.TestCase):
    def test_integrity(self):
        f = frame(0)
        self.assertEqual(len(unpack(f)), 716)
        self.assertIsNone(unpack(f[1:]))
        self.assertIsNone(unpack(f[:240] + b'X' + f[241:]))
        self.assertIsNone(unpack(frame(0, corrupt=True)))
        self.assertIsNone(unpack(frame(3)))

    def test_gap(self):
        groups = Groups()
        self.assertIsNone(groups.push(bytes(728)))
        self.assertIsNone(groups.push(frame(0)))
        self.assertIsNone(groups.push(bytes(728)))
        self.assertEqual(groups.push(frame(2)), [unpack(frame(0)), None, unpack(frame(2))])

    def test_reacquire(self):
        groups = Groups()
        groups.push(frame(0))
        self.assertEqual(groups.push(frame(2)), [None, None, unpack(frame(2))])
        groups.push(frame(0))
        groups.push(frame(1))
        self.assertEqual(groups.push(frame(2)), [unpack(frame(i)) for i in range(3)])


@unittest.skipUnless(importlib.util.find_spec('_kcbs_evs'), 'optional EVS module not built')
class NativeDecoder(unittest.TestCase):
    def test_contract(self):
        import _kcbs_evs
        for words, flags in [(bytes(33), bytes(1)), (bytes(60*33 - 1), bytes(60)),
                             (bytes(60*33), bytes([2])*60), (bytes(121*33), bytes(121))]:
            with self.assertRaises(ValueError):
                _kcbs_evs.decode(words, flags)
        for n in (60, 120):
            self.assertIsNone(_kcbs_evs.decode(bytes(n*33), bytes(n)))


if __name__ == '__main__':
    unittest.main()
