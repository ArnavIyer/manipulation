# Mac Mini Training Handoff: Piper Tabletop Diffusion Policy

You are running on a **Mac Mini M4 Pro (64 GB unified memory)** starting from an empty working directory. Your goal is to set up `lerobot`, verify the copied dataset, train a baseline **Diffusion Policy** on Apple Silicon (`mps`), validate its offline predictions, and produce a clean checkpoint to copy back to the Jetson for real-robot rollout.

---

## 1. Dataset Overview & Transfer

Copy the converted dataset (only ~9.4 MB) from the Jetson into your local workspace:

```bash
scp -r arnav@<JETSON_HOST>:/home/arnav/diffpol/datasets/sockball_bowl_20261212 ./datasets/
scp arnav@<JETSON_HOST>:/home/arnav/diffpol/datasets/sockball_bowl_20261212.report.json ./datasets/
```

### Verified Dataset Specification (`sockball_bowl_20261212`)

- **Format:** `LeRobotDataset` codebase `v3.0` (`verified: true`)
- **Repo ID:** `local/sockball_bowl_20261212`
- **Robot type:** `piper` (AgileX Piper 6-DoF arm + 100 mm parallel gripper, teleoperated via GELLO)
- **Task:** `"Place the sockball into the bowl"` (`1` task total)
- **Size:** `16` episodes, `2,959` frames (~8.8 s to 16.7 s per episode), **`15` FPS**
- **Sync quality (from conversion report):**
  - Context & wrist cameras (`30` FPS source) max sync offset across all 16 episodes: `<= 35.4 ms` (mean `~14–16 ms`)
  - Teleoperation log (`50` Hz source) max sync offset: `<= 14.7 ms` (mean `~5.1 ms`), `0` dropped rows

### Feature Schema & Units

Every frame contains:

| Feature Key | Dtype / Codec | Shape | Description & Units |
|---|---|---|---|
| `observation.images.context` | `video` (`h264`, `yuv420p`, 15 FPS) | `(200, 320, 3)` | Overhead tabletop RGB (`CV2L7610012F`, `[height, width, channels]`) |
| `observation.images.wrist` | `video` (`h264`, `yuv420p`, 15 FPS) | `(200, 320, 3)` | Wrist-mounted RGB (`CV2L7610005W`, `[height, width, channels]`) |
| `observation.state` | `float32` | `(7,)` | **Measured** follower state: `[j1, j2, j3, j4, j5, j6, gripper]` in **radians** (joints 1–6) and **metres** (gripper aperture) |
| `action` | `float32` | `(7,)` | **Final clamped command target** sent to Piper: `[j1, j2, j3, j4, j5, j6, gripper]` in **radians** and **metres** |

---

## 2. Mac Environment Setup

Match **`lerobot==0.4.4`** (same version that generated the `v3.0` dataset on the Jetson) in an isolated Python 3.10–3.12 virtual environment:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install "lerobot==0.4.4" av matplotlib
```

Verify MPS and dataset loading (use `video_backend="pyav"` on macOS if `torchcodec` is unavailable):

```python
import torch
from lerobot.datasets.lerobot_dataset import LeRobotDataset

print("MPS available:", torch.backends.mps.is_available())
ds = LeRobotDataset(
    repo_id="local/sockball_bowl_20261212",
    root="./datasets/sockball_bowl_20261212",
    video_backend="pyav",
)
print("episodes:", ds.num_episodes, "frames:", len(ds))
sample = ds[0]
for k, v in sample.items():
    if hasattr(v, "shape"):
        print(k, v.shape, v.dtype)
```

Expected output: `episodes: 16`, `frames: 2959`, image tensors `(3, 200, 320)` `float32`, state/action `(7,)` `float32`.

---

## 3. Training Diffusion Policy on Apple Silicon (`mps`)

### Important Config Constraints

1. **Image dimensions are `200×320` (`H=200, W=320`).**
   - `DiffusionConfig` defaults to `crop_shape=None` (uses full `200×320` images).
   - If you enable random cropping, keep `crop_shape` strictly `<= [200, 320]` (for example `[180, 288]`). **Do not** set `224×224` or `240×240` or it will fail because image height is `200`.
2. **MPS stability:** Run with `PYTORCH_ENABLE_MPS_FALLBACK=1`. If macOS dataloader workers hang during PyAV video decoding, set `--num_workers=0` (or `2`).
3. **Training length for a 16-episode setup test:**
   - The `lerobot` default is `100,000` steps (`batch_size=8`), which is overkill for 16 episodes. Start with **`15,000–20,000` steps** at `batch_size=16` or `32` (with checkpoints every `5,000` steps) to confirm clean loss convergence first.
4. **Pretrained vision backbone note:** `DiffusionConfig` defaults to `vision_backbone=resnet18`, `pretrained_backbone_weights=None`, `use_group_norm=True`. With only 16 episodes, you can first test the default `resnet18` setup (or compare against ImageNet-pretrained weights if generalization is weak — check `lerobot==0.4.4`'s `DiffusionConfig` validation on `use_group_norm` vs `pretrained_backbone_weights` before setting it).

### Recommended Baseline Command

```bash
PYTORCH_ENABLE_MPS_FALLBACK=1 lerobot-train \
  --dataset.repo_id=local/sockball_bowl_20261212 \
  --dataset.root=./datasets/sockball_bowl_20261212 \
  --dataset.video_backend=pyav \
  --policy.type=diffusion \
  --policy.device=mps \
  --policy.push_to_hub=false \
  --output_dir=./outputs/train/sockball_bowl_dp_test \
  --job_name=sockball_bowl_dp_test \
  --steps=20000 \
  --batch_size=16 \
  --num_workers=0 \
  --log_freq=200 \
  --save_freq=5000 \
  --wandb.enable=false
```

*(Optionally also run a quick split check holding out 2 episodes, e.g. `--dataset.episodes="[0,1,2,3,4,5,6,7,8,9,10,11,12,13]"`, and evaluate predicted actions on episodes `14` and `15`.)*

---

## 4. Validation Checklist Before Handing Checkpoint Back to Jetson

Before copying the checkpoint back to the Jetson, verify all of the following:

1. **Loss convergence:** Confirm training loss decreases smoothly without `NaN`/`Inf` values on `mps`.
2. **Offline policy rollout sanity check:** Load the saved checkpoint via `DiffusionPolicy.from_pretrained("./outputs/train/sockball_bowl_dp_test/checkpoints/last/pretrained_model")`, feed sequential observations from a sample episode (`policy.reset()` + `policy.select_action(obs)`), and verify:
   - Predicted joint errors (`rad` → convert to `deg` for readability) and gripper errors (`m` → `mm`) closely track the ground-truth `action` trajectory.
   - No sudden out-of-range spikes (compare against dataset min/max in `meta/stats.json`).
3. **Jetson inference speed check (DDIM):** The default `DiffusionConfig` uses `noise_scheduler_type="DDPM"` with `num_train_timesteps=100` (`n_obs_steps=2`, `horizon=16`, `n_action_steps=8`). Because the Jetson will run inference in real time at `15` Hz, test whether switching inference to DDIM with fewer denoising steps (e.g. `10–16` steps) preserves low prediction error in your offline check, and document the recommended inference settings.

---

## 5. Deliverable Back to the Jetson

When finished, deliver:

1. The trained checkpoint directory (`.../checkpoints/<step>/pretrained_model/`, containing `config.json`, `model.safetensors`, `policy_preprocessor.json`, `policy_postprocessor.json`, etc.).
2. A brief summary of:
   - Final training steps, batch size, wall-clock time on M4 Pro, and final training loss.
   - Offline action MSE/MAE on a sample (and/or held-out) episode, in degrees and mm.
   - Exact model contract for the Jetson runner: `fps=15`, `context` & `wrist` RGB size `320×200`, `n_obs_steps=2`, `horizon=16`, `n_action_steps=8`, `rad_m` units, and whether DDIM step reduction is safe to use.
