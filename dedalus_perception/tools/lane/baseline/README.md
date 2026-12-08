# Lane · baseline (classical pipeline)

**Owner:** Alessandro

```
Camera RGB → IPM (BEV) → colour filters (HLS white, LAB yellow) + Sobel-X → sliding window → RANSAC parabola → e_y, e_ψ, κ
```

## Structure

- `lane_detection/` — core library (`perspective.py`, `color_filter.py`, `sliding_window.py`, `evaluation.py`)
- `config/lane_params.yaml` — camera and thresholding parameters
- `scripts/` — offline evaluation, visualization, and ablation scripts (run on recorded CARLA sessions)
- `test/` — unit tests (`test_color_filter.py`)

Design and mathematical documentation lives in [`../../../docs/`](../../../docs/README.md).

## Camera geometry note

With the current camera (FOV 90°, 1.5 m high, pitch −8°) the BEV numbers change:
bottom row v = 539 → 3.47 m, row v = 275 → 11.42 m from the vehicle centre (add ~1.4 m for `base_link` at the rear axle), horizon v = 202.5 px.
`PerspectiveTransformer.from_camera_info_json(...)` loads the camera values directly from a session's `camera_info.json`.

## Running offline scripts

From `dedalus_perception/tools/lane/baseline/`:

```bash
python scripts/evaluate_segmentation.py --rgb <session>/rgb --seg <session>/segmentazione --output scripts/output_images/output_eval
python scripts/test_sliding_window.py --rgb <session>/rgb --seg <session>/segmentazione --output scripts/output_images/output_sliding_window
```

Evaluation: same protocol as [`../unet/`](../unet/README.md) (masks at 960×540, same test frames, IoU / precision / recall / F1, ms per frame),
plus the error on `e_y` and `e_ψ` against the CARLA truth in `info.csv`.

Recorded sessions and generated images (`datasets/`, `output_images/`, `scripts/rgb/`, `scripts/segmentation/`) are gitignored and shared outside Git.
