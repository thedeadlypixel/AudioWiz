# Audio Wiz - Cardputer & ADV

All-in-one audio toolkit for **M5Cardputer / M5Cardputer-ADV** — real-time audio visualizer, metronome, and voice recorder. Powered by the built-in microphone.

Created by **Tunç Yalçın** ([thedeadlypixel](https://github.com/thedeadlypixel))

## Features

### 🎵 Visualizer — 10 Modes

| # | Mode | Description |
|---|------|-------------|
| 01 | **BARS** | Frequency spectrum bars |
| 02 | **PULSE** | Concentric pulsing circles |
| 03 | **LINE** | Amplitude waveform line |
| 04 | **RADAR** | Scanning radar with FFT blips |
| 05 | **WAVES** | Multi-layered sine waves |
| 06 | **RAIN** | Audio-reactive falling rain |
| 07 | **BURST** | Exploding particles from center |
| 08 | **DRIFT** | Particles flowing from edges |
| 09 | **GRID** | Tron-style oscillating wireframe |
| 10 | **GALAXY** | Spinning star field with differential rotation |

Any key cycles forward, **Left arrow** cycles backward.

### 🎹 Metronome

- BPM range: **60–320** (adjust with **Up/Down**)
- Time signatures: **2/4, 3/4, 4/4, 5/4, 6/8** (cycle with **Left/Right**)
- Visual pendulum with phase-based motion
- Downbeat (bip) highlighted in **red**, others in **green**
- Cumulative beat indicators

### 🎙️ Recorder

- **5-second** audio clips via built-in microphone
- Up to **3 recordings** in memory (no SD card needed)
- **SD card** support for unlimited storage
- Waveform preview with playback position
- Listen, navigate, delete on-device

## Controls

| Key | Function |
|-----|----------|
| **ENTER** | Select / Play / Record |
| **Arrows (ADV)** | Navigate / Adjust BPM / Time signature |
| **W / S** | Alternate navigation (classic Cardputer) |
| **R** | Record (in Recorder) |
| **A / D** | Alternate time signature (classic Cardputer) |
| **DEL** | Go back / Delete |
| **Any key** | Next visualizer mode |
| **Left arrow** | Previous visualizer mode |

## Building

Built with [PlatformIO](https://platformio.org/) and Arduino framework for ESP32-S3.

```bash
pio run -t build    # Compile
pio run -t upload   # Upload to device
pio device monitor  # Serial console
```

### Dependencies

- [M5Cardputer](https://github.com/m5stack/M5Cardputer)
- [arduinoFFT](https://github.com/kosme/arduinoFFT)

These are automatically resolved by PlatformIO via `platformio.ini`.

## License

MIT
