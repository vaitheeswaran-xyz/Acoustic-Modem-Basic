# Acoustic modem: text over sound

A laptop plays text as two audible tones. An NXP FRDM-MCXN236 board hears them with its
onboard microphone, repairs transmission errors, and prints the text.

```
text -> length + CRC -> error-correction code -> shuffle -> 1800 / 2400 Hz tones -> speaker
                                                                                      | air
text <- CRC check <- repair (Viterbi) <- unshuffle <- tone detection <- DMA <- microphone
```

| | |
|---|---|
| Modulation | Continuous-phase BFSK, 1800 Hz = 0, 2400 Hz = 1 |
| Speed | 100 bits/s on air, about 6 characters/s plus 1.1 s per message |
| Message size | 0 to 255 bytes |
| Error correction | Convolutional code, rate 1/2, K = 7, soft Viterbi decoder, interleaved |
| Error detection | CRC-8 on the header, CRC-16 on the text |

## Layout

| Path | What it is |
|---|---|
| `host_tx/acoustic_tx.py` | Transmitter, offline decoder, command line |
| `host_tx/modem_protocol.py` | Frame format: CRCs, error correction, interleaving |
| `firemware_rx/frdmmcxn236_pdm_interrupt/main.c` | Board program: clocks, main loop, printed reports |
| `.../micfil_dma.c` | Microphone capture into a DMA ring |
| `.../bfsk_rx.c` | Receiver: tone detection, sync, timing, message assembly |
| `.../fec.c` | CRCs, de-interleaver, Viterbi decoder |
| `.../phase2_main.c` | Optional microphone test program (peak meter) |
| `.../tests/` | PC tests that run the board's receiver code |
| `mcuxsdk/` | NXP MCUXpresso SDK, not part of this repository |

## Set up

- **Laptop:** Python 3 with `numpy` and `sounddevice` (`matplotlib` only for `--plot`), and the
  system package `libportaudio2`. The tests also need `gcc`.
- **Board:** VS Code with NXP's MCUXpresso extension, which installs the Arm toolchain. Put the
  SDK in `mcuxsdk/`. The extension writes `armgcc/mcux_include.json` with the paths on your machine.

## Build and flash

In VS Code, import `firemware_rx/frdmmcxn236_pdm_interrupt` with the MCUXpresso extension. Or from
a terminal in its `armgcc` folder:

```bash
cmake --preset debug && cmake --build --preset debug
```

```bash
/usr/local/LinkServer/LinkServer flash MCXN236:FRDM-MCXN236 load debug/pdm_interrupt.elf
```

For the microphone test program, configure with `cmake --preset debug -DAPP_MAIN=phase2_main.c`.
Switch back with `-DAPP_MAIN=main.c`.

## Use

Open `/dev/ttyACM0` at 115200 baud, then from the project folder:

```bash
python3 host_tx/acoustic_tx.py --msg "hello board" --amp 0.1
```

```
[sync] 11 bytes coming, score=99%, 1800 Hz -10 dB (clarity 58), 2400 Hz -11 dB (clarity 41)
[RX] CRC ok, 11 bytes, repaired bits 0.0% (0 of 208): "hello board"
```

| You see | Meaning |
|---|---|
| `clarity` | How far each tone stands above the other one during its own bits, in dB. Higher is better. |
| `repaired bits` | Bit errors on air that were corrected. Exact when the CRC is ok. |
| `CRC FAILED` | Too damaged to repair. `^` marks characters that are probably wrong. |
| `SIGNAL LOST` | The sound stopped early. The part that arrived is shown. |
| `BAD HEADER` | A message start was heard, but not its length. |
| `[status]` | Every 5 s: peak level, CPU load (per mille), slowest decode, lost audio |

**If reception is poor,** try a *lower* `--amp` or laptop volume first. At 100 % volume, `--amp 0.1`
arrived more cleanly than 0.5. Then move the board away from reflecting surfaces.

**Laptop and board must use the same format version.** Version 1 recordings, such as the original
`test.wav`, are reported as `bad header`.

## Test

No board needed:

```bash
python3 firemware_rx/frdmmcxn236_pdm_interrupt/tests/test_bfsk_rx.py
```

```bash
python3 host_tx/test_modem_protocol.py
```
