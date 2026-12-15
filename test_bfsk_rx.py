#!/usr/bin/env python3
"""PC tests for bfsk_rx.c: the real transmitter feeding the real receiver.

Run:  python3 tests/test_bfsk_rx.py
"""
import ctypes
import pathlib
import subprocess
import sys
import tempfile
import unittest

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "host_tx"))
import acoustic_tx as tx  # noqa: E402

SYNC, OK, CRC_FAIL, LOST, BAD_HEADER = 1, 2, 3, 4, 5
BODY_START = tx.SYNC_LEN + tx.HEADER_BITS  # first on-air bit of the text
FS = 16000
MIC_NOISE = 0.002


class Event(ctypes.Structure):
    _fields_ = [("event", ctypes.c_int32), ("sample", ctypes.c_uint32),
                ("score", ctypes.c_float), ("length", ctypes.c_uint32),
                ("payload", ctypes.c_uint8 * 256),
                ("received", ctypes.c_uint32), ("coded_bits", ctypes.c_uint32),
                ("repaired_bits", ctypes.c_uint32), ("sync_errors", ctypes.c_uint32),
                ("doubtful", ctypes.c_uint8 * 256),
                ("tone_db", ctypes.c_float * 2), ("clarity_db", ctypes.c_float * 2)]


_tmp = tempfile.TemporaryDirectory()
_so = pathlib.Path(_tmp.name) / "rx.so"
subprocess.run(["gcc", "-std=gnu99", "-O2", "-Wall", "-Wextra", "-Werror", "-Wdouble-promotion",
                "-shared", "-fPIC", "-o", str(_so), str(HERE / "rx_shim.c"),
                str(HERE.parent / "bfsk_rx.c"), str(HERE.parent / "fec.c"), "-lm"], check=True)
lib = ctypes.CDLL(str(_so))
lib.fec_crc8.restype = ctypes.c_uint8
lib.fec_crc16.restype = ctypes.c_uint16


def run_receiver(x):
    """Float audio (+-1) -> 32-bit mic words -> C receiver -> raw events."""
    pcm = (np.clip(x, -1, 1) * (2**31 - 256)).astype(np.int32)
    ev = (Event * 64)()
    n = lib.shim_run(pcm.ctypes.data_as(ctypes.c_void_p), len(pcm), ev, 64)
    return ev[:n]


def receive(x):
    return [(e.event, bytes(e.payload[:e.length]), e.sample, e.score) for e in run_receiver(x)]


def messages(x):
    return [p for e, p, _, _ in receive(x) if e == OK]


def kinds(x):
    return [e for e, _, _, _ in receive(x)]


def burst(msg, amp=0.3, shape="none"):
    return tx.modulate(tx.build_frame_bits(msg), FS, amp, shape).astype(np.float64)


def noisy(x, sigma=MIC_NOISE, seed=1):
    return x + np.random.default_rng(seed).normal(0, sigma, len(x))


def sigma_for(snr_db, amp=0.3):
    """Noise level for a given SNR (measured over the full 0-8 kHz band)."""
    return amp / np.sqrt(2) / 10 ** (snr_db / 20)


def add_clicks(x, per_second, rng):
    """Random 50 ms bursts of noise, 5x louder than the signal."""
    x = x.copy()
    for _ in range(rng.poisson(per_second * len(x) / FS)):
        p = rng.integers(0, len(x))
        n = len(x[p:p + 800])
        x[p:p + 800] += rng.normal(0, 1.5, n)
    return x


def scale_symbols(x, first, count, gain):
    """Change the volume of some symbols of a burst (symbol 0 = first preamble bit)."""
    x = x.copy()
    start = int(0.3 * FS) + first * 160
    x[start:start + count * 160] *= gain
    return x


def echoey_room(x, seed, decay_s=0.2):
    """Random room: the direct sound plus an equally loud, fading tail of echoes."""
    n = int(decay_s * FS)
    h = np.random.default_rng(seed).normal(size=n) * np.exp(-6.9 * np.arange(n) / n)
    h /= np.sqrt(np.sum(h ** 2))
    h[0] += 1
    size = len(x) + n
    y = np.fft.irfft(np.fft.rfft(x, size) * np.fft.rfft(h, size), size)
    return 0.3 * y / np.abs(y).max()


class BfskRx(unittest.TestCase):
    def test_crcs_match_standard_check_values(self):
        c8, c16 = 0, 0xFFFF
        for b in b"123456789":
            c8, c16 = lib.fec_crc8(c8, b), lib.fec_crc16(c16, b)
        self.assertEqual((c8, c16), (0xF4, 0x29B1))

    def test_decodes_message_and_reports_sync_first(self):
        ev = receive(noisy(burst(b"hello")))
        self.assertEqual([e[0] for e in ev], [SYNC, OK])
        self.assertEqual(ev[1][1], b"hello")
        self.assertGreater(ev[0][3], 0.95)

    def test_decodes_with_digitally_silent_background(self):
        self.assertEqual(messages(burst(b"hello")), [b"hello"])

    def test_decodes_empty_payload(self):
        ev = receive(noisy(burst(b"")))
        self.assertEqual([(e[0], e[1]) for e in ev][-1], (OK, b""))

    def test_decodes_longest_payload_with_200ppm_clock_mismatch(self):
        msg = bytes(range(255))
        x = burst(msg)
        for ppm in (-200, 200):
            t = np.arange(int(len(x) * 0.999)) * (1 + ppm * 1e-6)
            self.assertEqual(messages(noisy(np.interp(t, np.arange(len(x)), x))), [msg], ppm)

    def test_decodes_at_any_start_offset_at_5db_snr(self):
        for off in range(0, 160, 7):
            x = np.concatenate([np.zeros(off), burst(b"offset")])
            sigma = 0.3 / np.sqrt(2) / 10 ** (5 / 20)
            self.assertEqual(messages(noisy(x, sigma, off)), [b"offset"], off)

    def test_decodes_all_transmit_shapes(self):
        for shape in ("none", "tukey", "hann"):
            self.assertEqual(messages(noisy(burst(b"shape", shape=shape))), [b"shape"], shape)

    def test_decodes_quiet_signal_with_dc_offset(self):
        self.assertEqual(messages(noisy(burst(b"far", amp=0.005) + 0.01, 0.001)), [b"far"])

    def test_decodes_back_to_back_frames(self):
        a, b = burst(b"one"), burst(b"two")
        gapless = np.concatenate([a[:-int(0.2 * FS)], b[int(0.3 * FS):]])
        self.assertEqual(messages(noisy(gapless)), [b"one", b"two"])

    def test_hopeless_frame_is_rejected_then_next_frame_decodes(self):
        x = np.concatenate([ruined(b"too damaged"), burst(b"good")])
        self.assertEqual(kinds(noisy(x)), [SYNC, CRC_FAIL, SYNC, OK])
        self.assertEqual(messages(noisy(x)), [b"good"])

    def test_every_payload_length_decodes(self):
        for n in list(range(0, 40)) + [100, 254, 255]:
            msg = bytes((7 * i + n) % 256 for i in range(n))
            self.assertEqual(messages(noisy(burst(msg))), [msg], n)

    def test_unreadable_header_is_reported_and_next_frame_decodes(self):
        x = burst(b"lost")
        start = int(0.3 * FS) + tx.SYNC_LEN * 160
        x[start:start + 44 * 160] = np.random.default_rng(0).normal(0, 0.3, 44 * 160)
        ev = kinds(noisy(np.concatenate([x, burst(b"next")])))
        self.assertEqual(ev, [BAD_HEADER, SYNC, OK])

    def test_cut_off_frame_does_not_block_the_next_one(self):
        cut = burst(b"x" * 200)[:int(4 * FS)]
        x = np.concatenate([cut, np.zeros(FS // 2), burst(b"next")])
        self.assertEqual(kinds(noisy(x)), [SYNC, LOST, SYNC, OK])
        self.assertEqual(messages(noisy(x)), [b"next"])

    def test_weak_tone_does_not_look_like_signal_loss(self):
        # Room echoes can nearly cancel one tone: 1800 Hz arrives 20 dB weaker.
        bits = tx.build_frame_bits(b"\x00echo")
        gain = np.repeat(np.where(bits == 1, 1.0, 0.1), 160)
        x = burst(b"\x00echo")
        x[int(0.3 * FS):int(0.3 * FS) + len(gain)] *= gain
        self.assertEqual(messages(noisy(x)), [b"\x00echo"])

    def test_tracks_clock_mismatch_of_500ppm_over_the_longest_message(self):
        msg = bytes(range(255))                        # 42 s on air, drifts by 2 bits
        x = burst(msg)
        for ppm in (-500, 500):
            t = np.arange(int(len(x) * 0.998)) * (1 + ppm * 1e-6)
            y = noisy(np.interp(t, np.arange(len(x)), x), sigma_for(0), 3)
            self.assertEqual(messages(y), [msg], ppm)

    def test_two_minutes_of_noise_gives_no_events(self):
        self.assertEqual(receive(noisy(np.zeros(120 * FS), 0.05)), [])

    def test_steady_tone_gives_no_events(self):
        t = np.arange(5 * FS) / FS
        for f in (1800, 2100, 2400):
            self.assertEqual(receive(noisy(0.3 * np.sin(2 * np.pi * f * t))), [], f)

    def test_sync_is_found_even_when_noise_lowers_its_score(self):
        scores = []
        for seed in range(100):
            found = [e[3] for e in receive(noisy(burst(b"hi"), sigma_for(-8), seed)) if e[0] == SYNC]
            scores += found[:1]
        self.assertGreaterEqual(len(scores), 99)
        self.assertLess(min(scores), 0.85)  # otherwise this test proves nothing

    def test_message_survives_80ms_fade(self):
        # 14 dB fade over 8 symbols in the payload: below the "lost" level, but short.
        x = scale_symbols(burst(b"fading"), BODY_START + 12, 8, 0.2)
        self.assertEqual(messages(noisy(x)), [b"fading"])

    def test_message_survives_6db_volume_drop(self):
        x = scale_symbols(burst(b"turned down"), BODY_START + 8, 150, 0.5)
        self.assertEqual(messages(noisy(x)), [b"turned down"])

    def test_short_message_after_long_one_is_terminated(self):
        ev = run_receiver(noisy(np.concatenate([burst(b"a long message"), burst(b"short")])))
        last = ev[-1]
        self.assertEqual((last.event, bytes(last.payload[:6])), (OK, b"short\0"))

    def test_digital_silence_gives_no_invalid_numbers(self):
        self.assertEqual(receive(np.zeros(FS)), [])
        self.assertTrue(lib.shim_metrics_finite())


def ruined(msg):
    """A burst whose text part is buried in noise, beyond repair."""
    x = burst(msg)
    start, end = int(0.3 * FS) + BODY_START * 160, len(x) - int(0.2 * FS)
    x[start:end] += np.random.default_rng(5).normal(0, 1.5, end - start)
    return x


def flipped(msg, *positions):
    """A burst with chosen frame bits inverted (bit 27 = first length bit)."""
    bits = tx.build_frame_bits(msg)
    for p in positions:
        bits[p] ^= 1
    return tx.modulate(bits, FS, 0.3).astype(np.float64)


class QualityReport(unittest.TestCase):
    def last(self, x, kind):
        ev = run_receiver(x)[-1]
        self.assertEqual(ev.event, kind)
        return ev

    def test_clean_frame_needs_no_repairs(self):
        ev = self.last(noisy(burst(b"clean")), OK)
        self.assertEqual((ev.received, ev.coded_bits), (5, 16 * 7))
        self.assertEqual((ev.repaired_bits, ev.sync_errors), (0, 0))
        self.assertEqual(sum(ev.doubtful[:5]), 0)

    def test_counts_exactly_how_many_bits_were_repaired(self):
        order = tx.build_frame_bits(b"hello")          # flip 6 spread-out text bits
        positions = [BODY_START + p for p in (3, 22, 41, 60, 79, 98)]
        self.assertLess(max(positions), len(order))
        ev = self.last(noisy(flipped(b"hello", *positions)), OK)
        self.assertEqual(bytes(ev.payload[:5]), b"hello")
        self.assertIn(ev.repaired_bits, (5, 6))        # a flip may fall in the 12 tail bits

    def test_counts_wrong_bits_in_the_sync_word(self):
        self.assertEqual(self.last(noisy(flipped(b"sync", 3, 20)), OK).sync_errors, 2)

    def test_cut_off_frame_delivers_the_part_that_arrived(self):
        msg = bytes(range(65, 91)) * 6
        x = np.concatenate([burst(msg)[:int(5 * FS)], np.zeros(FS // 2)])
        ev = self.last(noisy(x), LOST)
        self.assertEqual(ev.length, len(msg))
        # 5 s - 0.3 s lead - 71 bits = 399 text bits = 3 whole blocks = 24 characters
        self.assertIn(ev.received, (23, 24))
        self.assertEqual(bytes(ev.payload[:23]), msg[:23])
        self.assertEqual(ev.payload[ev.received], 0)

    def test_marks_most_wrong_characters_of_an_unrepairable_message(self):
        msg = b"hello from my laptop"
        wrong = caught = right = false_marks = 0
        for seed in range(150):
            for ev in run_receiver(noisy(burst(msg), sigma_for(-14), seed)):
                if ev.event != CRC_FAIL or ev.length != len(msg):
                    continue
                for i in range(len(msg)):
                    if ev.payload[i] != msg[i]:
                        wrong, caught = wrong + 1, caught + ev.doubtful[i]
                    else:
                        right, false_marks = right + 1, false_marks + ev.doubtful[i]
        print(f"  doubtful marks: {caught}/{wrong} wrong characters, {false_marks}/{right} right ones")
        self.assertGreater(wrong, 50)
        self.assertGreater(caught / wrong, 0.75)

    def test_reports_tone_loudness_in_db_below_full_scale(self):
        ev = run_receiver(noisy(burst(b"level", amp=0.1)))[0]  # 0.1 = -20 dB
        self.assertEqual(ev.event, SYNC)
        self.assertAlmostEqual(ev.tone_db[0], -20, delta=0.5)
        self.assertAlmostEqual(ev.tone_db[1], -20, delta=0.5)

    def test_shows_which_tone_is_weaker(self):
        bits = tx.build_frame_bits(b"weak")
        for weak in (0, 1):
            x = burst(b"weak", amp=0.1)
            start = int(0.3 * FS)
            x[start:start + len(bits) * 160] *= np.repeat(np.where(bits == weak, 0.5, 1.0), 160)
            ev = run_receiver(noisy(x, 0.0005))[0]
            self.assertAlmostEqual(ev.tone_db[weak], -26, delta=0.7)
            self.assertAlmostEqual(ev.tone_db[1 - weak], -20, delta=0.7)

    def test_clarity_shows_one_tone_being_covered_by_the_other(self):
        x = burst(b"cover", amp=0.3)
        x += 0.1 * np.sin(2 * np.pi * 2400 * np.arange(len(x)) / FS)  # 9.5 dB below the signal
        ev = run_receiver(noisy(x, 0.0005))[0]
        self.assertAlmostEqual(ev.clarity_db[0], 9.5, delta=1)
        self.assertGreater(ev.clarity_db[1], 20)


class NoisePerformance(unittest.TestCase):
    """Success rates. Limits sit a little below the values measured on 2026-12-15
    for frame format v2: 100% down to -12 dB, about 80% at -13 dB, 100% with two
    clicks/s. Format v1 (no error correction) got 16% at -10 dB, 25% with one click/s.
    Raise them when the modem improves, never lower them to make a change pass."""
    MSG = b"hello from my laptop"
    TRIALS = 200

    def success_rate(self, make_audio):
        good = 0
        for seed in range(self.TRIALS):
            got = messages(make_audio(seed))
            self.assertIn(got, ([], [self.MSG]), "wrong text accepted")
            good += got == [self.MSG]
        return good / self.TRIALS

    def test_success_rate_in_steady_noise(self):
        x = burst(self.MSG)
        for snr, limit in ((0, 0.99), (-8, 0.99), (-10, 0.99), (-12, 0.95), (-13, 0.65)):
            with self.subTest(snr_db=snr):
                rate = self.success_rate(lambda seed: noisy(x, sigma_for(snr), seed))
                print(f"  steady noise {snr:4d} dB : {rate:4.0%}")
                self.assertGreaterEqual(rate, limit)

    def test_success_rate_with_two_loud_clicks_per_second(self):
        x = burst(self.MSG)
        rate = self.success_rate(lambda seed: add_clicks(
            noisy(x, sigma_for(5), seed), 2.0, np.random.default_rng(seed)))
        print(f"  two clicks per second : {rate:4.0%}")
        self.assertGreaterEqual(rate, 0.97)

    def test_success_rate_in_echoey_rooms_with_weak_1800hz(self):
        # These rooms are deliberately harsh. Format v1: 11%, with balancing 30%.
        bits = tx.build_frame_bits(self.MSG)
        x = burst(self.MSG)
        start = int(0.3 * FS)
        x[start:start + len(bits) * 160] *= np.repeat(np.where(bits == 0, 0.5, 1.0), 160)
        good = sum(self.MSG in messages(noisy(echoey_room(x, s), 0.005, s)) for s in range(self.TRIALS))
        print(f"  echo, 1800 Hz weak   : {good / self.TRIALS:4.0%}")
        self.assertGreaterEqual(good / self.TRIALS, 0.50)

    def test_bad_header_does_not_lose_later_messages_at_minus_3db(self):
        # In format v1 a damaged length byte lost about half of the next messages.
        x = burst(b"first")
        start = int(0.3 * FS) + tx.SYNC_LEN * 160
        x[start:start + 44 * 160] = 0
        later = [b"m%d" % i for i in range(1, 6)]
        x = np.concatenate([x] + [burst(m) for m in later])
        got = sum(len(set(messages(noisy(x, sigma_for(-3), seed))) & set(later)) for seed in range(20))
        print(f"  after a bad header   : {got}/100 later messages")
        self.assertGreaterEqual(got, 99)


if __name__ == "__main__":
    unittest.main()
