# pet-detect

A tiny audio classifier that hears when the robot's head is being scratched (the onboard
mic sits there). ~20 KB CNN over 40-band log-mel windows, sub-millisecond inference.

Ported from `apirrone/microduck_pet_detect`. The worker shares one 16 kHz mono
S16_LE subscription from zeluxd between the classifier and the ambient sound sentry.
Enable `[audio].pet_detect` in robotd's configuration to coo when petting starts.

- **Library**: `PettingDetector` applies streaming hysteresis. `worker::PetHandle`
  reconnects to the selected microphone and publishes events to robotd.
- **`pet-detect`**: run `pet-detect --live` to watch the probability while you
  scratch the head. It uses `ZELUX_AUDIO_SOCKET` or `/run/zelux-audio/audio.sock`.
  For a recording, pipe raw mono 16 kHz S16_LE samples to its standard input.
- **`pet-features`** (binary): dumps log-mel features of a WAV — the training side of the
  train/infer parity contract.
- **`models/pet_detect.onnx`**: the trained model, shipped in the release as
  `models/pet_detect.onnx`.

## Retraining

`training/train.py` (PyTorch) extracts features THROUGH the `pet-features` binary — the
same code path the robot runs. Put labelled mono 16 kHz WAV recordings from the
selected microphone in `data/petting/` and `data/normal/` (walking, motors, and
ambient sound). Training recordings are kept outside the repository.

```bash
cargo build --release -p pet-detect --bin pet-features
uv run --with torch --with onnx training/train.py
```

and commit the refreshed `models/pet_detect.onnx`.
