# Camera · recording and shared camera model

**Owner:** Jamileth

| File | What |
|---|---|
| `comune.py` | Shared settings (map, host, camera and LiDAR mounts, YOLO) and helper functions used by all scripts. Change settings **only here**. |
| `01_registra.py` | Records a session in CARLA: RGB, depth, segmentation, 3D LiDAR. Saves `camera_info.json` and `info.csv` (with the CARLA truth for the lane: `e_y`, `e_psi`). |
| `02_riconosci.py` | YOLO on a recorded session; obstacle position in `base_link` (metres ahead of the rear axle, + left) from depth and `camera.py`. No CARLA needed. |
| `03_demo_live.py` | Live demo in CARLA (YOLO while driving), saves a video. |
| `05_test_sensori.py` | Quick check that CARLA sends sensor data. |
| `camera.py` | Shared camera model: K, pose, pixel ↔ base_link, ground homography, bird's-eye view. |
| `camera_info.json` | Template; the real one is written in each session folder. |
| `LEGGIMI.md` | Step-by-step guide (Italian). |

Run every script from this folder (`python 01_registra.py`), so that `import comune` and `import camera` work.

```python
from camera import CameraModel
cam = CameraModel.from_json("dati/train_s01/camera_info.json")   # base_link = rear axle
```
