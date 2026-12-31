"""Synthetic Linux usbmon fixtures. No scanner access."""
import io
import struct
import unittest
from ir_usb_compare import frames, compare, Sample


def trace(*chunks):
    out = bytearray(struct.pack('<IHHIIII', 0xa1b2c3d4, 2, 4, 0, 0, 262144, 220))
    for i, data in enumerate(chunks):
        n = len(data)
        hdr = struct.pack('<QBBBBHbbqiiII', i, 67, 3, 129, 2, 2, 45, 0, 1, i, 0, n, n)
        out.extend(struct.pack('<IIII', 1, i, 64+n, 64+n) + hdr.ljust(64, b'\0') + data)
    return io.BytesIO(out)


class UsbTest(unittest.TestCase):
    def test_split_bulk_and_variable_header(self):
        chunks = [b'\x02\x80abcdef', b'ghijklmn', b'\x06\x86abcd12', b'34', b'\x02\x83xyz']
        found = list(frames(trace(*chunks), 2, 2, 16, 8))
        self.assertEqual(found, [(1000003, b'abcdefghijklmn1234'), (1000004, b'xyz')])
        self.assertEqual(list(frames(trace(*chunks), 2, 3, 16, 8)), [])

    def test_reject_incomplete_or_flagged(self):
        for chunks in [(b'\x02\xc2ab',), (b'\x0c\x82a',), (b'\x02\x80a',),
                       (b'\x02\x80a', b'\x02\x83b'), (b'\x02\x82a', b'\x02\x82b')]:
            with self.assertRaises(ValueError):
                list(frames(trace(*chunks), 2, 2, 16, 8))
        with self.assertRaises(ValueError):
            list(frames(io.BytesIO(trace(b'\x02\x82abc').getvalue()[:-1]), 2, 2, 16, 8))

    def test_require_order_and_clock_consistency(self):
        raw = [Sample(i*20000, bytes([i])) for i in range(5)]
        usb = [Sample(1000000+i*20000, bytes([i])) for i in range(5)]
        self.assertEqual(compare(raw, usb), [0, 1, 2, 3, 4])
        usb[2] = Sample(1040000, b'other')
        self.assertEqual(compare(raw, usb), [0, 1, 3, 4])
        with self.assertRaises(ValueError):
            compare(raw, usb[::-1])
        with self.assertRaises(ValueError):
            compare(raw, usb[:2])
        usb[-1] = Sample(1150000, b'\x04')
        with self.assertRaises(ValueError):
            compare(raw, usb)
