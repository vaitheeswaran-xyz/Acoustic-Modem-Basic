"""Frame format v2 of the acoustic modem: framing, CRCs and error correction.

This file and firemware_rx/.../fec.c + bfsk_rx.c implement the same format.
Change both or neither.

    | preamble 0xAAAA | Barker-11 | header: length + CRC-8 | body: text + CRC-16 |
    |     16 bits     |  11 bits  |  coded, always 44 bits |  coded, 16L+44 bits |

"Coded" means: rate-1/2 convolutional code (K = 7, so every data bit influences
14 sent bits), ended with 6 zero bits, then interleaved (shuffled) so that a
click which hits neighbouring bits on air leaves isolated errors after
unshuffling. Those are what the Viterbi decoder repairs best.
"""
import numpy as np

PREAMBLE = [1, 0] * 8                                  # 0xAA 0xAA
BARKER = [1, 1, 1, 0, 0, 0, 1, 0, 0, 1, 0]
SYNC_LEN = len(PREAMBLE) + len(BARKER)                 # 27 bits
MAX_PAYLOAD = 255

G1, G2 = 0o171, 0o133                                  # code polynomials
TAIL = 6                                               # zero bits that end each code run
STATES = 64
HEADER_BITS = 2 * (8 + 8 + TAIL)                       # 44
BLOCK_BITS = 128                                       # interleaver block


# ------------------------------------------------------------------- CRCs
def crc8(data: bytes, seed: int = 0x00) -> int:
    """CRC-8, poly 0x07, MSB first, no reflection, no final XOR."""
    crc = seed
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def crc16(data: bytes, seed: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE, poly 0x1021."""
    crc = seed
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


# ------------------------------------------------------ convolutional code
def _parity(v: int) -> int:
    return bin(v).count("1") & 1


def conv_encode(bits) -> np.ndarray:
    """Two output bits per input bit. The second is inverted so that long runs
    of equal input bits still make the tone change (needed for bit timing)."""
    state, out = 0, []
    for b in list(bits) + [0] * TAIL:
        window = (int(b) << 6) | state                 # newest bit on the left
        out += [_parity(window & G1), 1 - _parity(window & G2)]
        state = window >> 1
    return np.array(out, dtype=np.uint8)


# _PREV[s] = the two states that can lead to s; _SIGN = the +-1 bits sent on the way
_PREV = np.array([[(s << 1) & 63, ((s << 1) & 63) | 1] for s in range(STATES)])
_SIGN = np.array([[[2 * _parity((((s >> 5) << 6) | p) & G1) - 1,
                    1 - 2 * _parity((((s >> 5) << 6) | p) & G2)] for p in _PREV[s]]
                  for s in range(STATES)], dtype=np.float64)


def viterbi_decode(soft) -> np.ndarray:
    """Most likely input bits for soft values (-1 = surely 0 ... +1 = surely 1)."""
    pairs = np.asarray(soft, dtype=np.float64).reshape(-1, 2)
    metric = np.full(STATES, -1e9)
    metric[0] = 0.0
    choices = []
    for pair in pairs:
        candidates = metric[_PREV] + _SIGN @ pair
        choice = candidates.argmax(axis=1)
        choices.append(choice)
        metric = candidates[np.arange(STATES), choice]
    state, bits = 0, []                                # the tail forces state 0
    for choice in reversed(choices):
        bits.append(state >> 5)
        state = _PREV[state, choice[state]]
    return np.array(bits[::-1][:-TAIL], dtype=np.uint8)


# ------------------------------------------------------------ interleaver
def interleave_order(n: int) -> np.ndarray:
    """order[k] = which coded bit is sent k-th. Neighbours on air end up 7 (short
    blocks) or 12 coded bits apart."""
    stride = 7 if n < 100 else 12
    return np.concatenate([np.arange(first, n, stride) for first in range(stride)])


def block_sizes(total: int) -> list:
    """128-bit blocks; the last one absorbs the remainder so it is never tiny."""
    sizes = []
    while total >= 2 * BLOCK_BITS:
        sizes.append(BLOCK_BITS)
        total -= BLOCK_BITS
    return sizes + [total]


def _interleave(coded, sizes):
    start, out = 0, []
    for n in sizes:
        out.append(coded[start:start + n][interleave_order(n)])
        start += n
    return np.concatenate(out)


def _deinterleave(values, sizes):
    start, out = 0, np.empty(len(values))
    for n in sizes:
        out[start + interleave_order(n)] = values[start:start + n]
        start += n
    return out


# ------------------------------------------------------------------ frame
def _bits(data: bytes) -> np.ndarray:
    return np.unpackbits(np.frombuffer(data, dtype=np.uint8))  # MSB first


def body_bits(length: int) -> int:
    return 2 * (8 * (length + 2) + TAIL)


def build_frame_bits(payload: bytes) -> np.ndarray:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload is {len(payload)} bytes, max is {MAX_PAYLOAD}")
    length = bytes([len(payload)])
    header = conv_encode(_bits(length + bytes([crc8(length, 0xFF)])))
    body = conv_encode(_bits(payload + crc16(length + payload).to_bytes(2, "big")))
    return np.concatenate([PREAMBLE, BARKER,
                           _interleave(header, [len(header)]),
                           _interleave(body, block_sizes(len(body)))]).astype(np.uint8)


def decode_header(soft):
    """44 soft values -> payload length, or None if the header is damaged."""
    length, crc = np.packbits(viterbi_decode(_deinterleave(soft, [HEADER_BITS]))).tolist()
    return length if crc == crc8(bytes([length]), 0xFF) else None


def decode_body(soft, length: int):
    """Soft values -> (payload, crc_ok, number of bits that had to be repaired)."""
    coded = _deinterleave(soft, block_sizes(len(soft)))
    bits = viterbi_decode(coded)
    repaired = int(((coded > 0) != conv_encode(bits)).sum())
    data = np.packbits(bits).tobytes()
    payload, received = data[:length], int.from_bytes(data[length:], "big")
    return payload, received == crc16(bytes([length]) + payload), repaired
