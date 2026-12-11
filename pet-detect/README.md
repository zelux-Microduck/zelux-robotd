# pet-detect

The classifier for the sound of head scratching was ported from `apirrone/microduck_pet_detect`. The upstream runtime describes a roughly 20 KB CNN operating on 40-band log-mel windows. Its sub-millisecond inference figure comes from the [upstream description](https://github.com/pollen-robotics/microduck/blob/626556779bb8601b2b0f57b372ad81c8f732eedc/pet-detect/README.md).

On ZELUX, the worker shares one 16 kHz mono S16_LE subscription from zeluxd between the classifier and the ambient sound sentry.
Enable `[audio].pet_detect` in robotd's configuration to coo when petting starts.

- **Library**: `PettingDetector` applies streaming hysteresis. `worker::PetHandle`
  reconnects to the selected microphone and publishes events to robotd.
- **`pet-detect`**: run `pet-detect --live` to watch the probability while you
  scratch the head. It uses `ZELUX_AUDIO_SOCKET` or `/run/zelux-audio/audio.sock`.
  For a recording, pipe raw mono 16 kHz S16_LE samples to its standard input.
- **`pet-features`** (binary): dumps log-mel features of a WAV — the training side of the
  train/infer parity contract.
- The ZELUX full release packages the upstream-trained [classifier weights](models/pet_detect.onnx) in the robotd component. [Release contents](https://github.com/zelux-Microduck/zelux-device-image/blob/main/docs/full-release.md)

## Retraining

`training/train.py` (PyTorch) extracts features THROUGH the `pet-features` binary — the
same code path the robot runs. Put labelled mono 16 kHz WAV recordings from the
selected microphone in `data/petting/` and `data/normal/` (walking, motors, and
ambient sound). Training recordings are kept outside the repository. Run the following from the `pet-detect/` directory.

```bash
cargo build --release -p pet-detect --bin pet-features
uv run --with torch --with onnx training/train.py
```

and commit the refreshed `models/pet_detect.onnx`.
