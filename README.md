🔊 Software-Defined Acoustic Modem (Data-Over-Sound)A physical-layer digital communication link that transmits arbitrary text and binary data through the air using audible sound waves—no Wi-Fi, Bluetooth, or cables required.A host computer encodes terminal messages into Continuous-Phase Binary Frequency-Shift Keying (CPFSK) audio tones played through standard speakers. An NXP FRDM-MCXN236 microcontroller captures the sound via its onboard digital MEMS microphone, demodulates the frequencies in real time using the Goertzel DSP algorithm, synchronizes packet frames with a Barker-11 sequence, and outputs the decoded text over USB serial.🎯 How It Works (End-to-End Overview)┌───────────────────────────┐                            ┌───────────────────────────────────┐
│   Host PC (Transmitter)   │                            │   FRDM-MCXN236 Board (Receiver)   │
│                           │     Acoustic Air-Link      │                                   │
│  Text Input               │   ──────────────────────►  │  Onboard PDM Mic (SPK0641)        │
│    ▼                      │     1800 Hz (Bit 0)        │    ▼                              │
│  Packet Framing + CRC-8   │     2400 Hz (Bit 1)        │  MICFIL + Ping-Pong eDMA (16 kHz) │
│    ▼                      │     @ 100 Baud             │    ▼                              │
│  CPFSK Audio Synthesizer  │                            │  Dual Goertzel DSP Filters        │
│    ▼                      │                            │    ▼                              │
│  Laptop Speakers          │                            │  Barker-11 Sync & CRC-8 Check     │
│                           │                            │    ▼                              │
│                           │                            │  USB VCOM Serial Output           │
└───────────────────────────┘                            └───────────────────────────────────┘
1. Encoding & Modulation (Host Transmitter)When a user types a message on the host computer, the Python transmitter (acoustic_tx.py) converts the ASCII characters into binary bits and wraps them in a structured communication frame:Preamble (0xAAAA): 16 alternating bits (10101010...) that wake up the receiver, allow microphone gain to settle, and establish symbol clock rhythm.Sync Word (Barker-11): An 11-bit sequence (11100010010) chosen for its sharp autocorrelation peak ($20.8\text{ dB}$ peak-to-sidelobe ratio), pinpointing the exact start sample of the payload.Length & Payload: A 1-byte length indicator ($1$–$255$ bytes) followed by the raw message bytes.CRC-8 Checksum: An 8-bit cyclic redundancy check (polynomial 0x07) computed over the length and payload to detect bit flips caused by room echoes or ambient noise.Each bit is mapped to an audio carrier frequency at 100 Baud ($10\text{ ms}$ per bit):Bit 0: $1800\text{ Hz}$Bit 1: $2400\text{ Hz}$To prevent audible speaker clicks and spectral splatter at bit transitions, the modulator integrates instantaneous frequency over time ($\phi[n] = 2\pi \sum f[m]/f_s$) to generate a phase-continuous waveform.2. Real-Time Audio Capture (Hardware DMA Pipeline)On the FRDM-MCXN236 (150 MHz ARM Cortex-M33), the onboard SPK0641 digital microphone outputs a 1-bit Pulse Density Modulation (PDM) stream:MICFIL Peripheral: Hardware decimation filters convert the raw PDM bitstream into signed 16-bit PCM audio at $16,000\text{ Hz}$ (giving 160 samples per $10\text{ ms}$ symbol).Ping-Pong eDMA Ring Buffer: A double-buffered Direct Memory Access (DMA) controller transfers 128-sample blocks ($8\text{ ms}$) into SRAM without CPU intervention. While the CPU processes one buffer, DMA fills the other—ensuring zero dropped audio samples.3. DSP Demodulation & Packet Recovery (Cortex-M33)Instead of computing a resource-heavy full-spectrum FFT, the receiver runs two lightweight Goertzel filters in parallel:Targeted Tone Detection: The Goertzel algorithm acts as a single-bin Discrete Fourier Transform (DFT) evaluating energy specifically at $1800\text{ Hz}$ ($k = 18$) and $2400\text{ Hz}$ ($k = 24$). Because $160$ samples at $16\text{ kHz}$ aligns to exact integer bins, spectral leakage is eliminated.Finite State Machine (FSM):IDLE: Monitors incoming audio energy against the ambient noise floor.SEARCH_SYNC: Slides a correlation template across normalized tone energy differentials $d = \frac{E_1 - E_0}{E_1 + E_0}$ until the Barker-11 peak locks onto frame timing.READ_LENGTH & READ_PAYLOAD: Samples symbol centers every $160$ samples to reconstruct the transmitted bytes.VERIFY_CRC: Validates the CRC-8 checksum; valid messages are printed immediately over USB UART (115200 baud), while corrupted frames are safely discarded.⚙️ System SpecificationsParameterValueNotesModulationContinuous-Phase BFSK (CPFSK)Eliminates phase jumps across symbol boundariesCarrier Frequencies$1800\text{ Hz}$ (0) / $2400\text{ Hz}$ (1)$600\text{ Hz}$ carrier separationSymbol Rate$100\text{ Baud}$ ($10\text{ ms}$ / symbol)Resistant to indoor room reverberationAudio Sample Rate$16,000\text{ Hz}$ (16-bit PCM)$160$ samples per symbol (exact integer DFT bins)Sync Header16-bit Preamble + 11-bit Barker$27\text{ bits}$ total synchronization headerError DetectionCRC-8 (Poly 0x07, Init 0x00)Covers Length + Payload bytesTarget MCUNXP FRDM-MCXN236ARM Cortex-M33 @ $150\text{ MHz}$, SPK0641 PDM Mic🚀 Quick Usage (Host Transmitter)The host transmitter (acoustic_tx.py) also includes a software loopback self-test and .wav file decoder for offline verification:# Install host Python dependencies
pip install numpy sounddevice

# Interactive terminal mode (type messages to transmit over speakers)
python3 acoustic_tx.py

# Transmit a single message
python3 acoustic_tx.py --msg "Hello from the acoustic air-link!"

# Run automated noisy-channel loopback self-test (30 dB down to 0 dB SNR)
python3 acoustic_tx.py --selftest

# Save modulated waveform to a WAV file and visualize spectrogram
python3 acoustic_tx.py --msg "Test" --save output.wav --plot --no-play
📂 Repository Structure├── host/
│   └── acoustic_tx.py          # Python CPFSK transmitter, WAV exporter & reference decoder
├── firmware/
│   ├── source/
│   │   ├── main.c              # MICFIL + Ping-Pong eDMA audio ingestion & UART output
│   │   ├── acoustic_rx.c       # Goertzel DSP filters, Barker-11 FSM & CRC-8 validator
│   │   └── acoustic_rx.h       # Protocol constants & DSP state structures
└── docs/
    └── flowcharts.md           # End-to-end execution, DMA timing & FSM diagrams
