The speech engine and how to check it

Waveshark reads speech with Whisper and speaks with Phonon through the
inference-bench program. This page is the checks that need hardware.

Measured numbers

| | Before (candle, CUDA) | After |
|---|---|---|
| Linux release binary | 132,637,272 bytes | 79,669,272 bytes |
| Crates, x86_64 Linux | 703 | 646 |
| Crates, x86_64 Windows | 595 | 536 |
| Crates, aarch64 Linux | 693 | 644 |
| Crates, macOS arm64 | 636 | 583 |
| `--probe 100`, no radio, wall time | 0.52 s | 0.51 s |
| CUDA libraries in `ldd` | none (loaded at run time) | none |

A real capture on the CPU engine, with CUDA_VISIBLE_DEVICES empty: the
PMR446 handheld reads as "One, two, three." through the whole receiver, with
and without noise reduction (`pmr446::a_handheld_on_pmr446_arrives_*`).

Checks left for a person

1. Desktop GPU, GPU1 only: start `~/.agents/bin/gpu-run 1 -- inference-bench serve --bind 127.0.0.1:18781 --model openai/whisper-large-v3-turbo --model gradium/phonon-31m-en`, then run the PMR446 tests with `WAVESHARK_SPEECH_ENGINE=http://127.0.0.1:18781`.
2. AMD laptop (`ssh winamd`, work under `C:\Users\tess\tools\waveshark`): copy the new waveshark.exe and run `waveshark.exe --probe 100` with no inference-bench installed. It must exit 0 and not mention CUDA. Then install inference-bench and repeat the PMR446 transcript, which runs on the CPU there.
3. Windows MSI size: build the MSI from this branch and compare with the 0.5.5 MSI.
