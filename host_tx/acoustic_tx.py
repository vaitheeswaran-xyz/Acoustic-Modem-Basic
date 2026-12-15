#!/usr/bin/env python3
"""
acoustic_tx.py - host transmitter for the BFSK acoustic modem.

Frame: see modem_protocol.py (format v2, with error correction)
BFSK : bit0 = 1800 Hz, bit1 = 2400 Hz, 100 baud. Phase-continuous.

Usage:
  python acoustic_tx.py                      interactive transmitter
  python acoustic_tx.py --msg "hello"        one-shot transmit
  python acoustic_tx.py --msg hi --save o.wav --plot     no speaker needed
  python acoustic_tx.py --selftest           CRC check + noisy software loopback
  python acoustic_tx.py --decode rec.wav     decode a recording (Audacity/phone)
  python acoustic_tx.py --devices            list audio devices
"""
import argparse
import sys
import wave

import numpy as np

from modem_protocol import (BARKER, HEADER_BITS, MAX_PAYLOAD, PREAMBLE, SYNC_LEN, body_bits,
                            build_frame_bits, crc8, crc16, decode_body, decode_header)

# ---------------------------------------------------------- physical layer
BAUD = 100
F0, F1 = 1800, 2400
MCU_FS = 16000


# -------------------------------------------------------------- modulator
def symbol_window(sps: int, shape: str, alpha: float) -> np.ndarray:
    """Per-symbol amplitude envelope.
    none  : constant envelope (pure CPFSK, best SNR)
    tukey : flat top, raised-cosine edges over `alpha` of the symbol
    hann  : full Hann per symbol (spec option; envelope hits zero every 10 ms)
    """
    if shape == "none":
        return np.ones(sps)
    if shape == "hann":
        return 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(sps) / sps)
    if shape == "tukey":
        w = np.ones(sps)
        m = max(1, int(alpha * sps / 2))
        r = 0.5 - 0.5 * np.cos(np.pi * np.arange(m) / m)
        w[:m] = r
        w[-m:] = r[::-1]
        return w
    raise ValueError(f"unknown shape {shape!r}")


def modulate(bits, fs=48000, amp=0.7, shape="none", alpha=0.25,
             lead_s=0.3, tail_s=0.2, ramp_s=0.005) -> np.ndarray:
    if fs % BAUD:
        raise ValueError("fs must be an integer multiple of the baud rate")
    sps = fs // BAUD
    freq = np.repeat(np.where(np.asarray(bits) == 1, F1, F0).astype(np.float64), sps)
    # one running phase accumulator => phase-continuous across symbols
    sig = np.sin(2 * np.pi * np.cumsum(freq) / fs)
    sig *= np.tile(symbol_window(sps, shape, alpha), len(bits))
    nr = int(ramp_s * fs)                                # click-free burst edges
    if nr > 1:
        ramp = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, nr))
        sig[:nr] *= ramp
        sig[-nr:] *= ramp[::-1]
    out = np.concatenate([np.zeros(int(lead_s * fs)), sig, np.zeros(int(tail_s * fs))])
    return (amp * out).astype(np.float32)


# ------------------------------------------- reference decoder (PC-side)
def decode_samples(x, fs, thresh=0.6):
    """Simple offline version of the MCU receiver (bfsk_rx.c): sub-symbol
    correlators -> soft metric -> full-pattern sync -> error correction -> CRC.
    It has no tone balancing or timing tracking, so the board does better.
    Returns (payload_or_None, reason, sync_score_0_to_1)."""
    x = np.asarray(x, dtype=np.float64)
    if fs % (BAUD * 8):                                  # crude resample to 16 kHz
        t_new = np.arange(0, len(x) / fs, 1.0 / MCU_FS)
        x = np.interp(t_new, np.arange(len(x)) / fs, x)
        fs = MCU_FS
    sps = fs // BAUD
    hop = sps // 8
    nb = len(x) // hop
    n = np.arange(len(x))

    def blocks(f):
        c = x * np.exp(-2j * np.pi * f * n / fs)
        return c[:nb * hop].reshape(nb, hop).sum(axis=1)

    k = np.ones(8)
    E0 = np.abs(np.convolve(blocks(F0), k, "valid")) ** 2
    E1 = np.abs(np.convolve(blocks(F1), k, "valid")) ** 2
    tot = E0 + E1
    d = (E1 - E0) / (tot + 1e-9 * (tot.max() if tot.size else 0) + 1e-30)

    pat = np.array(PREAMBLE + BARKER) * 2.0 - 1.0
    K = len(d) - 8 * (SYNC_LEN - 1)
    if K <= 0:
        return None, "too short", 0.0
    score = sum(pat[i] * d[8 * i:8 * i + K] for i in range(SYNC_LEN))
    k0 = int(np.argmax(score))
    s = float(score[k0]) / SYNC_LEN
    if s < thresh:
        return None, "no sync", s

    def read_soft(first, count):
        idx = k0 + 8 * (first + np.arange(count))
        return d[idx] if idx[-1] < len(d) else None

    header = read_soft(SYNC_LEN, HEADER_BITS)
    if header is None:
        return None, "truncated", s
    length = decode_header(header)
    if length is None:
        return None, "bad header", s
    body = read_soft(SYNC_LEN + HEADER_BITS, body_bits(length))
    if body is None:
        return None, "truncated", s
    payload, crc_ok, _ = decode_body(body, length)
    return (payload, "ok", s) if crc_ok else (None, "crc fail", s)


# ------------------------------------------------------------------ I/O
def save_wav(path, audio, fs):
    pcm = (np.clip(audio, -1, 1) * 32767).astype("<i2")
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(fs)
        w.writeframes(pcm.tobytes())


def load_wav(path):
    with wave.open(path, "rb") as w:
        fs, ch, sw = w.getframerate(), w.getnchannels(), w.getsampwidth()
        raw = w.readframes(w.getnframes())
    if sw != 2:
        raise ValueError("only 16-bit WAV supported")
    x = np.frombuffer(raw, dtype="<i2").astype(np.float64) / 32768.0
    return (x.reshape(-1, ch)[:, 0] if ch > 1 else x), fs


def plot(audio, fs, title):
    import matplotlib.pyplot as plt
    t = np.arange(len(audio)) / fs
    fig, ax = plt.subplots(3, 1, figsize=(11, 9))
    ax[0].plot(t, audio, lw=0.4)
    ax[0].set_title(f"{title} - waveform")
    z0 = int(0.3 * fs)
    ax[1].plot(t[z0:z0 + int(0.15 * fs)], audio[z0:z0 + int(0.15 * fs)], lw=0.6)
    ax[1].set_title("zoom: first 15 symbols (look for envelope dips / phase jumps)")
    ax[2].specgram(audio, NFFT=fs // 25, Fs=fs, noverlap=fs // 50, cmap="magma")
    ax[2].set_ylim(0, 4000)
    for f in (F0, F1):
        ax[2].axhline(f, color="c", lw=0.4, ls="--")
    ax[2].set_title("spectrogram (dashed = 1800 / 2400 Hz)")
    plt.tight_layout()
    plt.show()


def transmit(msg, args):
    payload = msg.encode("ascii")
    bits = build_frame_bits(payload)
    audio = modulate(bits, args.fs, args.amp, args.shape, args.alpha)
    print(f" frame: {len(bits)} bits, {len(audio) / args.fs:.2f} s, "
          f"{len(payload)} of max {MAX_PAYLOAD} characters")
    if args.save:
        save_wav(args.save, audio, args.fs)
        print(f" saved {args.save}")
    if args.plot:
        plot(audio, args.fs, f"'{msg}'")
    if not args.no_play:
        import sounddevice as sd
        sd.play(audio, samplerate=args.fs, device=args.device)
        sd.wait()
        print(" done.")


# ------------------------------------------------------------- self-test
def selftest(fs=MCU_FS, trials=20):
    assert crc8(b"123456789") == 0xF4, "CRC-8 check value mismatch"
    assert crc16(b"123456789") == 0x29B1, "CRC-16 check value mismatch"
    p = b"Hi"
    assert len(build_frame_bits(p)) == SYNC_LEN + HEADER_BITS + body_bits(len(p))
    assert build_frame_bits(b"")[:16].tolist() == PREAMBLE
    print("CRC check values OK, framing length OK")

    rng = np.random.default_rng(1)
    snrs = [10, 0, -5, -8, -10]
    print(f"\nLoopback at fs={fs} Hz, wideband SNR, {trials} trials each (frame success rate)")
    print(f"{'shape':8s}" + "".join(f"{s:>7d}dB" for s in snrs))
    for shape in ("none", "tukey", "hann"):
        row = []
        for snr in snrs:
            ok = 0
            for _ in range(trials):
                msg = bytes(rng.integers(32, 127, rng.integers(1, 12)).tolist())
                a = modulate(build_frame_bits(msg), fs, shape=shape).astype(np.float64)
                a = np.concatenate([np.zeros(rng.integers(0, fs // BAUD)), a])
                pw = np.mean(a[np.abs(a) > 1e-9] ** 2)
                a += rng.normal(0, np.sqrt(pw / 10 ** (snr / 10)), len(a))
                got, _, _ = decode_samples(a, fs)
                ok += got == msg
            row.append(ok / trials)
        print(f"{shape:8s}" + "".join(f"{r:>8.0%} " for r in row))
    print("\nFalse-sync check on noise only:")
    fa = sum(decode_samples(rng.normal(0, 0.3, fs * 3), fs)[0] is not None for _ in range(50))
    print(f" {fa}/50 false frames accepted")



# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--fs", type=int, default=48000, help="TX sample rate (default 48000; must be multiple of 100)")
    ap.add_argument("--amp", type=float, default=0.7, help="peak amplitude 0-1")
    ap.add_argument("--shape", choices=["none", "tukey", "hann"], default="none")
    ap.add_argument("--alpha", type=float, default=0.25, help="tukey taper fraction")
    ap.add_argument("--msg", help="transmit once and exit")
    ap.add_argument("--save", help="write WAV file")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--no-play", action="store_true")
    ap.add_argument("--device", help="sounddevice output device id/name")
    ap.add_argument("--devices", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--decode", metavar="WAV")
    args = ap.parse_args()
    if args.device is not None and args.device.isdigit():
        args.device = int(args.device)

    if args.devices:
        import sounddevice as sd
        print(sd.query_devices())
        return
    if args.selftest:
        selftest()
        return
    if args.decode:
        x, fs = load_wav(args.decode)
        payload, why, s = decode_samples(x, fs)
        print(f"{why} (sync score {s:.2f})", payload.decode("ascii", "replace") if payload is not None else "")
        return
    if args.msg is not None:
        transmit(args.msg, args)
        return

    print("=" * 50)
    print(f" ACOUSTIC MODEM TX  f0={F0} f1={F1} baud={BAUD} fs={args.fs} shape={args.shape}")
    print("=" * 50)
    while True:
        try:
            msg = input("Message (Ctrl+C to exit): ").strip()
            if msg:
                transmit(msg, args)
        except (UnicodeEncodeError, ValueError) as e:
            print(f" Rejected: {e}")
        except (KeyboardInterrupt, EOFError):
            print("\nExiting.")
            break


if __name__ == "__main__":
    main()
