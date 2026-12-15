#!/usr/bin/env python3
"""Tests for the shared frame format.  Run: python3 host_tx/test_modem_protocol.py"""
import unittest

import numpy as np

import modem_protocol as mp


def soft(bits):
    return np.asarray(bits) * 2.0 - 1.0


class Protocol(unittest.TestCase):
    def test_crc_standard_check_values(self):
        self.assertEqual(mp.crc8(b"123456789"), 0xF4)
        self.assertEqual(mp.crc16(b"123456789"), 0x29B1)

    def test_code_survives_scattered_errors(self):
        data = np.random.default_rng(1).integers(0, 2, 200)
        received = soft(mp.conv_encode(data))
        received[::20] *= -1                           # 5 % of all bits wrong
        np.testing.assert_array_equal(mp.viterbi_decode(received), data)

    def test_interleaver_sends_every_bit_once(self):
        for n in list(range(44, 256, 2)):
            self.assertEqual(sorted(mp.interleave_order(n)), list(range(n)))

    def test_interleaver_separates_neighbours(self):
        for n in (44, 128, 254):
            self.assertGreaterEqual(np.abs(np.diff(mp.interleave_order(n))).min(), 7)

    def test_blocks_cover_the_body_and_are_never_tiny(self):
        for length in range(mp.MAX_PAYLOAD + 1):
            sizes = mp.block_sizes(mp.body_bits(length))
            self.assertEqual(sum(sizes), mp.body_bits(length))
            self.assertLess(max(sizes), 2 * mp.BLOCK_BITS)
            if len(sizes) > 1:
                self.assertGreaterEqual(min(sizes), mp.BLOCK_BITS)

    def test_frame_round_trip(self):
        for payload in (b"", b"x", b"hello", bytes(range(255))):
            values = soft(mp.build_frame_bits(payload))[mp.SYNC_LEN:]
            self.assertEqual(mp.decode_header(values[:mp.HEADER_BITS]), len(payload))
            self.assertEqual(mp.decode_body(values[mp.HEADER_BITS:], len(payload)), (payload, True, 0))

    def test_damaged_header_is_rejected_not_misread(self):
        rng = np.random.default_rng(2)
        accepted = sum(mp.decode_header(rng.uniform(-1, 1, mp.HEADER_BITS)) is not None for _ in range(1000))
        self.assertLess(accepted, 12)                  # CRC-8: about 1 in 256

    def test_rejects_too_long_payload(self):
        with self.assertRaises(ValueError):
            mp.build_frame_bits(bytes(256))


if __name__ == "__main__":
    unittest.main()
