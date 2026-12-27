[Audio Wiz - Cardputer & ADV](https://github.com/thedeadlypixel/AudioWiz/blob/main/assets/logo.png)

# Audio Wiz - Cardputer & ADV

All-in-one audio toolkit for **M5Stack Cardputer / M5Cardputer-ADV** — real-time audio visualizer, metronome, and voice recorder. Powered by the built-in microphone.

Created by **Dead Red Pixel Studio** ([thedeadlypixel](https://github.com/thedeadlypixel)) — [deadredpixelstudio.com](https://deadredpixelstudio.com/)

> Not affiliated with FreeAI or M5Stack. Open-source project.

## Features

* **Visualizer** — 10 modes (BARS, PULSE, LINE, RADAR, WAVES, RAIN, BURST, DRIFT, GRID, GALAXY). Any key cycles forward, Left arrow cycles backward.
* **Metronome** — BPM 60–320 (Up/Down), time signatures 2/4, 3/4, 4/4, 5/4, 6/8 (Left/Right). Pendulum with downbeat highlighted in red, others in green. Cumulative beat indicators.
* **Recorder** — Streaming SD card recording (up to 10 seconds per file). 3 pre-allocated RAM buffers for listen-only mode. Navigate with ADV arrow keys (; , . /). Delete recordings. MEM full warning corrected.
* **Credits page** — Redesigned as CREDITS (DEAD / RED / PIXEL logo, "AudioWiz by" / "Dead Red Pixel Studio").

## Screens

1. **Splash** — logo and 2-second loading bar; SD card checked after splash
2. **Menu** — Visualizer / Metronome / Recorder / About (CREDITS)
3. **Visualizer** — active visual mode with frequency display
4. **Metronome** — BPM, time signature, pendulum, beat indicators, RUNNING / STOP status
5. **Recorder** — Record / Play / List / Delete. 10s SD recording. "SD READ ERROR" if load fails (was "-- LOADING --"). Delete also works on failed recordings.
6. **CREDITS** — Logo DEAD (white) RED (red) PIXEL (white), alt text "AudioWiz by" / "Dead Red Pixel Studio"

## Controls

| Key | Function |
|-----|----------|
| **ENTER** | Select / Play / Record / Confirm |
| **ADV arrows** (; , . /) | Navigate menus, Adjust BPM / Time signature |
| **W / S** | Alternate navigation (classic Cardputer alias) |
| **DEL** | Go back / Delete recording |
| **Any key** | Next visualizer mode |
| **Left arrow** | Previous visualizer mode |
| **fn + keys** | Alternate functions (see main.cpp) |

## Building

Built with [PlatformIO](https://platformio.org/) and Arduino framework for ESP32-S3.

```shell
pio run -e cardputer-adv    # Compile
pio device monitor -b 115200    # Serial console
```

### Flashing (Launcher slot)

The firmware is written to the Launcher's slot at `0x5c0000`, keeping the factory Launcher intact.

```shell
# Copy the built firmware
cp .pio/build/m5stack-cardputer/firmware.bin AudioWiz.bin

# Write to slot via serial
# Uses esptool.py flash protocol (2048 byte chunks)
# See main.cpp for Launcher protocol details
```

### Alternative: Over SD

SD card contains `AudioWiz.bin` — Launcher menu → AudioWiz → Select to apply.

## SD card

microSD card supports unlimited recordings (streaming, 10s max per file).

```
/llm5/  →  /audiowiz/
  AudioWiz.bin               Firmware image for Launcher slot
  recordings/                User recordings (raw files)
```

## First-time setup

On boot: Launcher → AudioWiz → Select. First run scans for SD card and loads CREDITS screen. No config.json needed — all settings baked into firmware. Launcher menu lets you re-select AudioWiz or cancel.

## Notes and limits

* RAM: 3 pre-allocated buffers (80KB each) for listen-only mode. Full 10s SD recording does not use RAM buffer.
* SD: 10s = 160KB (8kHz, 16-bit mono). Streaming writes in 512-byte sector chunks.
* Error handling: "SD READ ERROR" if load fails (was "-- LOADING --"). Delete also works on failed recordings.
* Metronome downbeat: always red (was green then red).
* Controls: ADV keys (; , . /) primary, W/S as backup alias.
* No external API keys needed — standalone device.

## License

MIT