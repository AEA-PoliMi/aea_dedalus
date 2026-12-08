# Mathematical & Logical Guide to `perspective.py`

This document provides a complete, from-the-ground-up explanation of everything implemented in [`lane_detection/perspective.py`](../tools/lane/baseline/lane_detection/perspective.py). It is written so that someone who has never studied computer vision or projective geometry can understand **why** each step exists, **how** every mathematical equation works from first principles, and **how the logical branches interact** (including when one operation completely excludes another).

---

## 1. High-Level Purpose: Why Do We Need This Script?

When a camera is mounted on the front of a vehicle (either inside the **CARLA simulator** or on the physical **Yahboom ROSMASTER R2** robot), it looks forward at the road at an angle. Because of **perspective projection**—the same optical phenomenon that makes railroad tracks appear to meet at the horizon—objects that are farther away look smaller and closer together:

1. **Parallel lane lines appear to converge** toward a vanishing point near the top of the image.
2. **Distances are distorted**: a 1-meter dash of paint near the front bumper might span 80 pixels vertically, while an identical 1-meter dash 12 meters ahead spans only 5 pixels.
3. **Road curvature is skewed**: a gentle curve in the road looks sharply bent in the upper rows of the camera image.

To measure real-world road geometry (such as lane curvature and how far off-center the car is) and to run sliding-window lane detection reliably, we want to transform the angled **Front-View (Perspective) Image** into a flat, top-down **Bird's-Eye View (BEV)**. This process is called **Inverse Perspective Mapping (IPM)**. In the resulting BEV image, parallel lane markings appear parallel again, and pixel coordinates map linearly to real-world meters on the flat road plane ($Z = 0$).

---

## 2. Architecture & Data Configuration (`PerspectiveConfig`)

In [`PerspectiveConfig`](../tools/lane/baseline/lane_detection/perspective.py#L20-L68), all physical and geometric parameters are grouped into a single Python `@dataclass`. They fall into five categories:

| Category | Parameters | Default Values | Physical / Geometric Meaning |
| :--- | :--- | :--- | :--- |
| **1. Sensor & Optics** | `img_width`, `img_height`, `fov_deg` | `960` px, `540` px, `66.1°` | Resolution and horizontal Field of View (FOV) of the Orbbec Astra Pro Plus RGB camera. |
| **2. Camera Extrinsics** | `cam_x`, `cam_y`, `cam_z`, `cam_pitch_deg` | `1.5` m, `0.0` m, `1.7` m, `-8.0°` | Where the camera is mounted relative to the center of the vehicle on the ground (`cam_x` forward, `cam_y` sideways, `cam_z` height above asphalt) and its nose-down tilt angle (`-8.0°`). |
| **3. Lens Distortion** | `enable_undistort`, `dist_coeffs` | `False`, `(0, 0, 0, 0, 0)` | Switch and 5-parameter vector $(k_1, k_2, p_1, p_2, k_3)$ to flatten radial/tangential lens curvature on physical cameras. |
| **4. Homography Mode** | `use_extrinsics` | `False` | Selector flag choosing between the **Trapezoid Mode** (`False`) and **Analytical Extrinsics Mode** (`True`). |
| **5. Ground & Pixel ROIs** | `src_points`, `dst_points`, `bev_x_near`, `bev_x_far`, `bev_y_half_width` | 4-point arrays, `4.69` m, `13.03` m, `2.0` m | The 4 corners of the road region in the camera image (`src_points`), where they should land in the top-down image (`dst_points`), and the corresponding physical road rectangle in meters. |

---

## 3. Logical Passages & Mutual Exclusions (When One Operation Excludes Another)

Before diving into the formulas, it is critical to understand the **control flow** of [`PerspectiveTransformer`](../tools/lane/baseline/lane_detection/perspective.py#L70-L256). The script contains **two major decision branches** where choosing one option completely bypasses another, plus a directional separation between forward and inverse warping.

```mermaid
flowchart TD
    Init["PerspectiveTransformer.__init__()"] --> K["compute_intrinsic_matrix()<br/>Computes 3x3 matrix K from width, height, fov_deg"]
    K --> HomographySwitch{"config.use_extrinsics?"}

    HomographySwitch -- "False (Default)" --> Trap["compute_homography_trapezoid()<br/>Uses pre-defined config.src_points"]
    HomographySwitch -- "True" --> Extr["compute_homography_extrinsics()<br/>1. Builds ground corners from bev_x_near, bev_x_far, bev_y_half_width<br/>2. Calls project_ground_to_image() using K, cam_x, cam_y, cam_z, cam_pitch_deg"]

    Trap --> StoreH["Stores H (homography_matrix) & H_inv (inv_homography_matrix)<br/>(EXCLUDES extrinsics, ground bounds & K from H calculation)"]
    Extr --> StoreH2["Stores H (homography_matrix) & H_inv (inv_homography_matrix)<br/>(EXCLUDES hardcoded config.src_points)"]

    subgraph Runtime ["Runtime Image Warping (warp_to_bev)"]
        InputImg["Input BGR Image (img_bgr)"] --> ValidCheck{"img_bgr is None or empty?"}
        ValidCheck -- "Yes" --> Err["Raise ValueError (Halts execution)"]
        ValidCheck -- "No" --> UndistortSwitch{"config.enable_undistort?"}
        UndistortSwitch -- "False (Default in CARLA)" --> NoOp["Bypass: Return original img_bgr<br/>(EXCLUDES cv2.undistort, K, and dist_coeffs)"]
        UndistortSwitch -- "True (Physical Robot)" --> DoUndistort["Run cv2.undistort(img_bgr, K, dist_coeffs)"]
        NoOp --> Warp["cv2.warpPerspective(image, H, (960, 540), INTER_LINEAR)"]
        DoUndistort --> Warp
        Warp --> OutputBEV["Output Top-Down BEV Image"]
    end
```

### Exclusion 1: Homography Mode (`use_extrinsics=False` vs. `use_extrinsics=True`)
In [`compute_homography()`](../tools/lane/baseline/lane_detection/perspective.py#L199-L208) (lines 199–207):
```python
if self.config.use_extrinsics:
    return self.compute_homography_extrinsics()
return self.compute_homography_trapezoid()
```
These two branches are **strictly mutually exclusive**:
* **When `use_extrinsics = False` (the default)**:
  * The script runs [`compute_homography_trapezoid()`](../tools/lane/baseline/lane_detection/perspective.py#L167-L174).
  * It uses **only** the 4 hardcoded pixel coordinates in `config.src_points` and `config.dst_points`.
  * **What is excluded?** It completely ignores [`compute_homography_extrinsics()`](../tools/lane/baseline/lane_detection/perspective.py#L176-L197) and [`project_ground_to_image()`](../tools/lane/baseline/lane_detection/perspective.py#L126-L165). Consequently, the physical mounting parameters (`cam_x`, `cam_y`, `cam_z`, `cam_pitch_deg`), the ground bounding box (`bev_x_near`, `bev_x_far`, `bev_y_half_width`), and even the intrinsic matrix `camera_matrix` ($K$, if `enable_undistort=False`) have **zero effect** on the resulting Bird's-Eye View warp! Even if you change `cam_pitch_deg` to `-45.0` in the config, nothing changes unless `use_extrinsics` is set to `True`.
* **When `use_extrinsics = True`**:
  * The script runs [`compute_homography_extrinsics()`](../tools/lane/baseline/lane_detection/perspective.py#L176-L197), which calls [`project_ground_to_image()`](../tools/lane/baseline/lane_detection/perspective.py#L126-L165) to calculate 4 fresh source pixel coordinates (`extrinsic_src_points`) from the 3D camera geometry and `bev_x_near`, `bev_x_far`, `bev_y_half_width`.
  * **What is excluded?** The hardcoded `config.src_points` array is completely ignored and bypassed.
  * *Subtlety to note*: Because `self.homography_matrix` is computed inside `__init__()`, if external code modifies `perspective.config.use_extrinsics = True` after creating the `PerspectiveTransformer` object (as seen in [`scripts/test_bev_and_filter.py`](../tools/lane/baseline/scripts/test_bev_and_filter.py#L87-L90)), it **must** manually re-call `compute_homography()` to overwrite the cached matrices.

> [!NOTE]
> **Why do the default numbers in both modes produce almost the exact same matrix?**
> In `PerspectiveConfig`, the default `src_points` (`[46.0, 539.0]`, `[914.0, 539.0]`, `[606.5, 275.0]`, `[353.5, 275.0]`) were originally calculated by plugging the exact defaults `bev_x_near = 4.69`, `bev_x_far = 13.03`, `bev_y_half_width = 2.0`, `cam_x = 1.5`, `cam_z = 1.7`, and `cam_pitch_deg = -8.0` into the extrinsic equations and rounding to the nearest half-pixel! Thus, with default settings, both branches agree to within a fraction of a pixel, but they remain two independent ways of calibrating the system (manual pixel picking vs. physical tape-measure calibration).

### Exclusion 2: Lens Undistortion (`enable_undistort=False` vs. `enable_undistort=True`)
In [`undistort()`](../tools/lane/baseline/lane_detection/perspective.py#L108-L124) (lines 121–124):
```python
if not self.config.enable_undistort:
    return img_bgr

return cv2.undistort(img_bgr, self.camera_matrix, self.dist_coeffs)
```
* **When `enable_undistort = False` (the default)**:
  * Simulated cameras in CARLA use an ideal mathematical pinhole projection with zero glass curvature.
  * The function immediately executes `return img_bgr`, acting as a zero-cost pass-through.
  * **What is excluded?** `cv2.undistort()` is skipped, and `self.dist_coeffs` is never used.
* **When `enable_undistort = True` (used on the physical robot)**:
  * Every frame passed to `warp_to_bev()` is first remapped through `cv2.undistort()` using `self.camera_matrix` ($K$) and `self.dist_coeffs` before the homography matrix $H$ is applied.

### Exclusion 3: Forward Warping (`warp_to_bev`) vs. Inverse Warping (`warp_to_perspective`)
* [`warp_to_bev()`](../tools/lane/baseline/lane_detection/perspective.py#L209-L233) transforms an image from the front camera view to the top-down view using `self.homography_matrix` ($H$) and **includes** the `self.undistort()` check.
* [`warp_to_perspective()`](../tools/lane/baseline/lane_detection/perspective.py#L235-L256) transforms a top-down BEV image (or detected lane mask) back into the front camera view using `self.inv_homography_matrix` ($H^{-1}$) and **excludes** lens distortion/undistortion entirely (it does not re-distort the image).
* In both functions, if the input array is `None` or has `size == 0`, a `ValueError` is raised immediately, excluding all mathematical processing.

---

## 4. Deep-Dive into the Mathematics (Step-by-Step for Beginners)

Let's walk through every mathematical operation in the exact order the script defines them, assuming no prior background in computer vision.

---

### 4.1. Coordinate Systems Used in the Script

To understand the equations, we must distinguish between the **three coordinate systems** that appear in [`perspective.py`](../tools/lane/baseline/lane_detection/perspective.py):

1. **2D Image Pixel Coordinates $(u, v)$**:
   * An image is a 2D grid of pixels of width $W = 960$ and height $H = 540$.
   * $u$ is the **horizontal column index**, starting at $u = 0$ on the **left edge** and increasing to the **right** ($u \in [0, 960]$).
   * $v$ is the **vertical row index**, starting at $v = 0$ on the **top edge** and increasing **downward** ($v \in [0, 540]$).
   * *Important for beginners*: Unlike standard high-school graphs where $y$ points up, in digital images the vertical axis $v$ points **down**!

2. **3D Vehicle / Ground Coordinates $(X_{\text{road}}, Y_{\text{road}}, Z_{\text{road}})$**:
   * Anchored on the flat road surface directly underneath the center of the vehicle:
     * $X_{\text{road}}$ points **forward** along the road (in meters).
     * $Y_{\text{road}}$ points **to the right** of the vehicle (in meters; negative values are to the left, positive values are to the right).
     * $Z_{\text{road}}$ points **upward** from the asphalt (in meters). Because we assume the road is flat, every point on the road surface has $Z_{\text{road}} = 0$.

3. **3D OpenCV Camera Optical Coordinates $(X_c, Y_c, Z_c)$**:
   * Centered at the pinhole (optical center) of the camera lens, tilted along with the camera housing:
     * $X_c$ points to the **right** of the camera lens (aligned with pixel axis $u$).
     * $Y_c$ points **downward** relative to the camera lens (aligned with pixel axis $v$).
     * $Z_c$ (the **optical axis** or **depth**) points **straight out the front of the camera lens**.

---

### 4.2. The Pinhole Camera & Intrinsic Matrix $K$ (`compute_intrinsic_matrix`)

**Lines 82–106** compute a $3 \times 3$ table of numbers called the **Camera Intrinsic Matrix ($K$)**. Its job is to describe the internal geometry of the camera—specifically, how a ray of light entering the lens at a given angle lands on a specific pixel $(u, v)$.

#### Step 1: Converting Field of View (FOV) from Degrees to Radians (Line 94)
```python
fov_rad = np.deg2rad(self.config.fov_deg)
```
Trigonometric functions in Python (`np.tan`, `np.sin`, `np.cos`) require angles in **radians**, where $180^\circ = \pi\text{ radians}$. The conversion formula is:
$$\text{FOV}_{\text{rad}} = \text{FOV}_{\text{deg}} \times \frac{\pi}{180}$$
With $\text{FOV}_{\text{deg}} = 66.1^\circ$:
$$\text{FOV}_{\text{rad}} = 66.1 \times \frac{3.14159265}{180} \approx 1.15366\text{ rad}$$

#### Step 2: Deriving the Focal Length in Pixels ($f_x, f_y$) (Lines 95–96)
```python
fx = self.config.img_width / (2.0 * np.tan(fov_rad / 2.0))
fy = fx
```
**Where does this formula come from?**
Imagine looking down at the camera from above. Light enters through a tiny point (the **pinhole**) and hits the digital sensor of width $W = 960\text{ pixels}$, located at a distance $f_x$ (the **focal length**, measured in pixel units) behind the pinhole:

```
          <---------- Sensor Width W (960 px) ---------->
          |----------------------+----------------------|
           \                     |                     /
            \  <- W/2 (480 px)-> | <- W/2 (480 px)->  /
             \                   |                   /
              \                  |                  /
               \                 | Focal           /
                \                | Length (fx)    /
                 \               |               /
                  \   FOV / 2    |   FOV / 2    /
                   \     |       |       |     /
                    \    v       |       v    /
                     \   .       |       .   /
                      \          |          /
                       \         |         /
                        \        |        /
                         \       |       /
                          \      |      /
                           \     |     /
                            \    |    /
                             \   |   /
                              \  |  /
                               \ | /
                                \|/
                                 O  <-- Camera Pinhole (Optical Center)
```

Cutting this symmetric triangle in half down the middle creates two right-angled triangles:
* The angle at the pinhole is half of the total Field of View: $\frac{\text{FOV}_{\text{rad}}}{2}$.
* The side **opposite** to this angle is half the image width: $\frac{W}{2}$.
* The side **adjacent** to this angle is the focal length: $f_x$.

From basic right-triangle trigonometry ($\tan(\theta) = \frac{\text{Opposite}}{\text{Adjacent}}$):
$$\tan\left(\frac{\text{FOV}_{\text{rad}}}{2}\right) = \frac{W / 2}{f_x}$$
Solving for $f_x$ by multiplying both sides by $f_x$ and dividing by $\tan(\text{FOV}_{\text{rad}}/2)$:
$$f_x = \frac{W}{2 \cdot \tan\left(\frac{\text{FOV}_{\text{rad}}}{2}\right)}$$
Plugging in our numbers ($W = 960$, $\text{FOV}_{\text{rad}}/2 \approx 0.57683\text{ rad}$, $\tan(0.57683) \approx 0.65071$):
$$f_x = \frac{960}{2 \times 0.65071} = \frac{480}{0.65071} \approx 737.65\text{ pixels}$$
Because the pixels on the camera sensor are **square** (their horizontal width equals their vertical height), the vertical focal length $f_y$ is identical to the horizontal focal length:
$$f_y = f_x \approx 737.65\text{ pixels}$$

#### Step 3: Finding the Principal Point / Optical Center $(c_x, c_y)$ (Lines 97–98)
```python
cx = self.config.img_width / 2.0
cy = self.config.img_height / 2.0
```
When a ray of light travels straight down the center of the lens ($X_c = 0, Y_c = 0$), where does it hit the pixel grid? Since pixel coordinates $(u, v)$ start at $(0, 0)$ in the top-left corner, the exact geometric center of the sensor (called the **principal point**) is halfway across the width and halfway down the height:
$$c_x = \frac{W}{2} = \frac{960}{2} = 480.0\text{ px}, \qquad c_y = \frac{H}{2} = \frac{540}{2} = 270.0\text{ px}$$

#### Step 4: Assembling the $3 \times 3$ Matrix $K$ (Lines 100–106)
Why pack $f_x, f_y, c_x, c_y$ into a $3 \times 3$ matrix? In projective geometry, storing parameters in a $3 \times 3$ matrix allows us to combine scaling ($f_x, f_y$) and shifting ($c_x, c_y$) into a single matrix multiplication:
$$K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix} = \begin{bmatrix} 737.65 & 0.0 & 480.0 \\ 0.0 & 737.65 & 270.0 \\ 0.0 & 0.0 & 1.0 \end{bmatrix}$$

---

### 4.3. Lens Distortion Correction (`undistort`)

**Lines 108–124** handle real-world glass lens imperfections via `cv2.undistort(img_bgr, self.camera_matrix, self.dist_coeffs)`.

When `enable_undistort = True`, OpenCV uses the **Brown-Conrady distortion model** with the 5 coefficients `dist_coeffs` $= (k_1, k_2, p_1, p_2, k_3)$:
1. **Normalized ideal coordinates**: A 3D ray at $(X_c, Y_c, Z_c)$ has ideal, pinhole-projected normalized coordinates:
   $$x = \frac{X_c}{Z_c}, \qquad y = \frac{Y_c}{Z_c}, \qquad r^2 = x^2 + y^2$$
   Here $r$ is the radial distance from the center of the lens.
2. **Radial Distortion ($k_1, k_2, k_3$)**: Curved glass bends light rays more (or less) strongly near the outer edges of the lens than at the center, causing straight lines to bow outward ("barrel distortion") or inward ("pincushion distortion"):
   $$x_{\text{radial}} = x \left(1 + k_1 r^2 + k_2 r^4 + k_3 r^6\right)$$
   $$y_{\text{radial}} = y \left(1 + k_1 r^2 + k_2 r^4 + k_3 r^6\right)$$
3. **Tangential Distortion ($p_1, p_2$)**: Occurs if the glass lens is slightly tilted and not perfectly parallel to the digital sensor chip:
   $$x_{\text{tangential}} = 2 p_1 x y + p_2 \left(r^2 + 2 x^2\right)$$
   $$y_{\text{tangential}} = p_1 \left(r^2 + 2 y^2\right) + 2 p_2 x y$$
4. **Total Distorted Coordinates & Remapping**:
   $$x_{\text{distorted}} = x_{\text{radial}} + x_{\text{tangential}}, \qquad y_{\text{distorted}} = y_{\text{radial}} + y_{\text{tangential}}$$
   $$u_{\text{distorted}} = f_x \cdot x_{\text{distorted}} + c_x, \qquad v_{\text{distorted}} = f_y \cdot y_{\text{distorted}} + c_y$$
   For every pixel $(u, v)$ in the corrected output image, `cv2.undistort` computes $(u_{\text{distorted}}, v_{\text{distorted}})$, looks up that location in the raw camera image, and copies the color over—flattening out the curved lens effect.

---

### 4.4. Projecting 3D Ground Points to 2D Pixels (`project_ground_to_image`)

**Lines 126–165** answer the question: *"If there is a painted spot on the flat road at $X_{\text{road}}$ meters in front of the car and $Y_{\text{road}}$ meters to the right, which pixel $(u, v)$ in the camera image will see it?"*

This takes place in **three geometric stages**: Translation, Rotation, and Perspective Division.

#### Stage 1: Translation from Vehicle Center to Camera Position (Lines 143–145)
```python
pts = np.asarray(ground_points_xy, dtype=np.float64)
dx = pts[:, 0] - self.config.cam_x
dy = pts[:, 1] - self.config.cam_y
```
The input `ground_points_xy` is an array of $N$ points, where column `0` is $X_{\text{road}}$ and column `1` is $Y_{\text{road}}$.
Because the camera is mounted at $(X_{\text{cam}}, Y_{\text{cam}}, Z_{\text{cam}}) = (\text{cam\_x}, \text{cam\_y}, \text{cam\_z}) = (1.5, 0.0, 1.7)$ meters relative to the vehicle center:
* The horizontal forward distance from the **camera** to the point on the road is:
  $$\Delta x = X_{\text{road}} - \text{cam\_x}$$
* The lateral sideways distance from the **camera** to the point on the road is:
  $$\Delta y = Y_{\text{road}} - \text{cam\_y}$$
* And because the road is at height $Z_{\text{road}} = 0$ while the camera is at height $\text{cam\_z} = 1.7\text{ m}$ above the road, any point on the ground is located at a vertical distance of $\text{cam\_z}$ **below** the camera!

#### Stage 2: 3D Pitch Rotation into the Tilted Camera Frame (Lines 147–155)
```python
alpha = np.deg2rad(-self.config.cam_pitch_deg)
cos_a = np.cos(alpha)
sin_a = np.sin(alpha)

x_cam = dy
y_cam = -dx * sin_a + self.config.cam_z * cos_a
z_cam = dx * cos_a + self.config.cam_z * sin_a
```
Let's unpack why these exact signs and cosines appear:

1. **Why `alpha = np.deg2rad(-self.config.cam_pitch_deg)`?**
   In the CARLA simulator convention, a downward nose-tilt (pitch) is stored as a **negative** number (`cam_pitch_deg = -8.0`). By negating it, $\alpha = -(-8.0^\circ) = +8.0^\circ \approx 0.13963\text{ rad}$ becomes a positive **downward tilt angle**.
2. **What if the camera were NOT tilted ($\alpha = 0^\circ$)?**
   If the camera looked straight ahead parallel to the flat ground ($\cos(0) = 1, \sin(0) = 0$), how would our road offsets $(\Delta x, \Delta y, \text{cam\_z})$ line up with the OpenCV camera axes $(X_c, Y_c, Z_c)$?
   * $X_c$ (right) is simply the sideways offset: $X_{c,0} = \Delta y$.
   * $Y_c$ (down) is how far **below** the camera the road is: $Y_{c,0} = +\text{cam\_z}$.
   * $Z_c$ (forward depth) is how far **in front** of the camera the road point is: $Z_{c,0} = \Delta x$.
3. **What happens when we tilt the camera downward by angle $\alpha$ around its horizontal $X_c$ axis?**
   * Because the rotation is purely nose-down (around the sideways $X_c$ axis), the sideways coordinate does not change at all:
     $$X_c = \Delta y$$
   * In the vertical-longitudinal $(Z_c, Y_c)$ plane, tilting the camera **downward** by angle $\alpha$ rotates the camera axes $(Z_c, Y_c)$ toward the ground. By standard 2D vector rotation, the point $(Z_{c,0}, Y_{c,0}) = (\Delta x, \text{cam\_z})$ expressed in the newly tilted camera axes becomes:
     $$\begin{bmatrix} Y_c \\ Z_c \end{bmatrix} = \begin{bmatrix} \cos\alpha & -\sin\alpha \\ \sin\alpha & \cos\alpha \end{bmatrix} \begin{bmatrix} \text{cam\_z} \\ \Delta x \end{bmatrix} = \begin{bmatrix} -\Delta x \sin\alpha + \text{cam\_z} \cos\alpha \\ \Delta x \cos\alpha + \text{cam\_z} \sin\alpha \end{bmatrix}$$
   * **Physical intuition check**:
     * As a point on the road gets farther ahead ($\Delta x$ increases), the term $-\Delta x \sin\alpha$ makes $Y_c$ smaller (higher up in the camera image).
     * Because the camera is tilted downward toward the road ($\sin\alpha > 0$), the camera's height $\text{cam\_z} \sin\alpha$ adds to the forward depth $Z_c$ along the tilted line of sight.

#### Stage 3: Pinhole Perspective Division (Lines 157–165)
```python
fx = self.camera_matrix[0, 0]
fy = self.camera_matrix[1, 1]
cx = self.camera_matrix[0, 2]
cy = self.camera_matrix[1, 2]

u = fx * (x_cam / z_cam) + cx
v = fy * (y_cam / z_cam) + cy
```
Now that we know the 3D position $(X_c, Y_c, Z_c)$ of the road point relative to the camera lens, how do we find which pixel $(u, v)$ it hits?
By **similar triangles** inside the pinhole camera:
$$\frac{u - c_x}{f_x} = \frac{X_c}{Z_c} \implies u = f_x \left(\frac{X_c}{Z_c}\right) + c_x$$
$$\frac{v - c_y}{f_y} = \frac{Y_c}{Z_c} \implies v = f_y \left(\frac{Y_c}{Z_c}\right) + c_y$$

> [!IMPORTANT]
> **Why dividing by $Z_c$ is the heart of perspective!**
> Notice that both $X_c$ and $Y_c$ are **divided by the depth $Z_c$**. When two lane lines are separated by a constant physical width ($X_c = \pm 2.0\text{ m}$), as you look farther down the road, $Z_c$ grows larger and larger. Dividing a constant width by a larger depth $Z_c$ produces a smaller pixel offset from the center $c_x$!
>
> In fact, as $\Delta x \to \infty$ (infinitely far down the road), where do parallel lines meet (the **horizon / vanishing point** $v_\infty$)?
> $$\lim_{\Delta x \to \infty} v = f_y \cdot \lim_{\Delta x \to \infty} \left(\frac{-\Delta x \sin\alpha + \text{cam\_z}\cos\alpha}{\Delta x \cos\alpha + \text{cam\_z}\sin\alpha}\right) + c_y = f_y \left(-\frac{\sin\alpha}{\cos\alpha}\right) + c_y = c_y - f_y \tan\alpha$$
> Plugging in $c_y = 270.0$, $f_y = 737.65$, and $\alpha = 8^\circ$ ($\tan 8^\circ \approx 0.14054$):
> $$v_\infty = 270.0 - 737.65 \times 0.14054 \approx 166.33\text{ px}$$
> That is the exact horizon value `v_inf=166.33` mentioned in the comment on line 42 of [`perspective.py`](../tools/lane/baseline/lane_detection/perspective.py#L42)!

#### Concrete Numerical Example (Verifying Line 46 of `perspective.py`)
Let's test this formula on the **Bottom-Left Ground Corner**: $X_{\text{road}} = 4.69\text{ m}$, $Y_{\text{road}} = -2.0\text{ m}$:
1. **Translation**:
   $$\Delta x = 4.69 - 1.5 = 3.19\text{ m}, \qquad \Delta y = -2.0 - 0.0 = -2.0\text{ m}$$
2. **Pitch Rotation** ($\alpha = 8^\circ \implies \cos 8^\circ \approx 0.99027, \sin 8^\circ \approx 0.13917$):
   $$X_c = -2.0\text{ m}$$
   $$Y_c = -3.19(0.13917) + 1.7(0.99027) = -0.44395 + 1.68346 = 1.2395\text{ m}$$
   $$Z_c = 3.19(0.99027) + 1.7(0.13917) = 3.15896 + 0.23659 = 3.3955\text{ m}$$
3. **Perspective Division**:
   $$u = 737.65 \times \left(\frac{-2.0}{3.3955}\right) + 480.0 = -434.48 + 480.0 \approx 45.52\text{ px} \quad (\text{rounded to } 46.0\text{ in } \texttt{src\_points})$$
   $$v = 737.65 \times \left(\frac{1.2395}{3.3955}\right) + 270.0 = 269.27 + 270.0 \approx 539.27\text{ px} \quad (\text{rounded to } 539.0\text{ in } \texttt{src\_points})$$

---

### 4.5. The Homography Matrix $H$ and Direct Linear Transform (`compute_homography_*`)

**Lines 167–208** compute two $3 \times 3$ matrices:
* `homography_matrix` ($H$): maps any pixel $(u, v)$ in the **Front Perspective Image** to its corresponding pixel $(u', v')$ in the **Bird's-Eye View (BEV) Image**.
* `inv_homography_matrix` ($H^{-1}$): maps any pixel $(u', v')$ in the **BEV Image** back to $(u, v)$ in the **Front Perspective Image**.

#### What is a Homography?
In projective geometry, if two cameras look at the **exact same flat plane** (such as the flat road surface $Z = 0$) from two different viewpoints (our front bumper camera vs. a virtual camera hovering straight overhead looking down), the pixel coordinates between the two views are related by a $3 \times 3$ matrix $H$ called a **planar homography**:

$$\begin{bmatrix} w \cdot u' \\ w \cdot v' \\ w \end{bmatrix} = H \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = \begin{bmatrix} h_{11} & h_{12} & h_{13} \\ h_{21} & h_{22} & h_{23} \\ h_{31} & h_{32} & h_{33} \end{bmatrix} \begin{bmatrix} u \\ v \\ 1 \end{bmatrix}$$

Why is there a third coordinate $1$ at the bottom and a scale factor $w$ on the left?
These are **homogeneous coordinates**. A normal $2 \times 2$ matrix can only rotate, scale, or shear an image—it cannot divide by depth to undo perspective convergence! By adding a $1$ as a 3rd row, the bottom row of $H$ computes a position-dependent denominator:
$$w = h_{31} u + h_{32} v + h_{33}$$
And the final 2D pixel coordinates $(u', v')$ in the Bird's-Eye View are obtained by dividing the first two rows by that denominator $w$:
$$u' = \frac{h_{11} u + h_{12} v + h_{13}}{h_{31} u + h_{32} v + h_{33}}, \qquad v' = \frac{h_{21} u + h_{22} v + h_{23}}{h_{31} u + h_{32} v + h_{33}}$$

#### Why Do We Need Exactly 4 Corner Points? (`cv2.getPerspectiveTransform`)
Look at the fractions for $u'$ and $v'$ above:
* The $3 \times 3$ matrix $H$ has $9$ entries ($h_{11}$ through $h_{33}$).
* However, multiplying all $9$ numbers by any constant (say, $2$) cancels out in the numerator and denominator! To fix the overall scale, OpenCV sets $h_{33} = 1$.
* That leaves **$8$ unknown numbers** ($h_{11}, h_{12}, h_{13}, h_{21}, h_{22}, h_{23}, h_{31}, h_{32}$)—known as the **8 degrees of freedom** of a 2D homography.

How does `cv2.getPerspectiveTransform(src, dst)` find those 8 unknown numbers?
If we know where one source pixel $(u_i, v_i)$ lands in the destination image $(u'_i, v'_i)$, we can multiply both sides of the $u'$ and $v'$ equations by the denominator $(h_{31} u_i + h_{32} v_i + 1)$ to eliminate the fraction:
$$h_{11} u_i + h_{12} v_i + h_{13} - u'_i u_i h_{31} - u'_i v_i h_{32} = u'_i$$
$$h_{21} u_i + h_{22} v_i + h_{23} - v'_i u_i h_{31} - v'_i v_i h_{32} = v'_i$$
Notice that:
* **Each pair of matching points** $(u_i, v_i) \leftrightarrow (u'_i, v'_i)$ gives us **2 linear equations** (one for $u'_i$, one for $v'_i$).
* Since we have **8 unknowns**, we need $\frac{8}{2} = \mathbf{4}$ **non-collinear corner points** ($4\text{ points} \times 2\text{ equations/point} = 8\text{ equations}$) to solve an exact $8 \times 8$ system of linear equations! This method is called the **Direct Linear Transform (DLT)**.

#### How the Trapezoid Maps to the Rectangle
In [`PerspectiveConfig`](../tools/lane/baseline/lane_detection/perspective.py#L40-L62), the 4 points are ordered counter-clockwise starting from the bottom-left:

| Corner Index & Name | Physical Ground Position $(X_{\text{road}}, Y_{\text{road}})$ | Source Pixel in Perspective View (`src_points`) | Destination Pixel in BEV (`dst_points`) |
| :--- | :--- | :--- | :--- |
| **0: Bottom-Left** | $(4.69\text{ m}, -2.0\text{ m})$ | $(46.0, 539.0)$ | $(240.0, 540.0)$ |
| **1: Bottom-Right** | $(4.69\text{ m}, +2.0\text{ m})$ | $(914.0, 539.0)$ | $(720.0, 540.0)$ |
| **2: Top-Right** | $(13.03\text{ m}, +2.0\text{ m})$ | $(606.5, 275.0)$ | $(720.0, 0.0)$ |
| **3: Top-Left** | $(13.03\text{ m}, -2.0\text{ m})$ | $(353.5, 275.0)$ | $(240.0, 0.0)$ |

Notice the geometry of this mapping:
1. **In the Perspective Image (`src_points`)**:
   * At the bottom of the frame ($v = 539$, close to the car at $4.69\text{ m}$), the $4.0\text{ m}$ road width spans from $u = 46$ to $u = 914$—a width of **$868\text{ pixels}$**.
   * Near the middle of the frame ($v = 275$, far ahead at $13.03\text{ m}$), the **exact same $4.0\text{ m}$ road width** spans only from $u = 353.5$ to $u = 606.5$—a width of only **$253\text{ pixels}$**! Together, these 4 points form a **trapezoid**.
2. **In the Bird's-Eye View (`dst_points`)**:
   * Both the bottom edge ($v' = 540$) and the top edge ($v' = 0$) are stretched/compressed horizontally to span from $u' = 240$ to $u' = 720$—a constant width of **$480\text{ pixels}$** centered inside the $960\text{-pixel}$-wide BEV canvas (leaving $240\text{ px}$ of margin on the left and right so curved lanes outside $\pm 2.0\text{ m}$ remain visible).
   * This gives the BEV image a clean, linear metric scale factor:
     $$\text{Lateral Scale} = \frac{4.0\text{ m}}{720 - 240\text{ px}} = \frac{4.0\text{ m}}{480\text{ px}} \approx 0.00833\text{ m/px} \quad (120\text{ px/m})$$
     $$\text{Longitudinal Scale} = \frac{13.03 - 4.69\text{ m}}{540 - 0\text{ px}} = \frac{8.34\text{ m}}{540\text{ px}} \approx 0.01544\text{ m/px} \quad (64.75\text{ px/m})$$

#### How $H^{-1}$ (`inv_homography_matrix`) is Computed (Lines 173 & 196)
Instead of computing the numerical matrix inverse `np.linalg.inv(h_matrix)`, the script calls `cv2.getPerspectiveTransform(dst_points, src_points)` with the arguments **swapped**. Mathematically, solving the DLT from `dst_points` $\to$ `src_points` produces the exact inverse projective transformation $H^{-1}$ normalized so that its bottom-right entry is also $1.0$.

---

### 4.6. Image Warping & Bilinear Interpolation (`warp_to_bev` and `warp_to_perspective`)

**Lines 209–256** apply the homography matrices to actual images using `cv2.warpPerspective(..., flags=cv2.INTER_LINEAR)`.

#### Why Does `cv2.warpPerspective` Work Backwards (Inverse Mapping)?
A beginner might think: *"For every pixel $(u, v)$ in the original image, multiply by $H$ to find $(u', v')$ and paint that pixel into the BEV image."*
If you tried that (**forward splatting**), the top of the trapezoid ($253\text{ pixels}$ wide) has to stretch across $480\text{ pixels}$ in the BEV image—leaving **empty black holes and gaps** between pixels where no source pixel landed!

To prevent holes, `cv2.warpPerspective` uses **Backward Mapping**:
1. It loops over every integer pixel coordinate $(u', v')$ in the **output** canvas ($960 \times 540$).
2. It multiplies $(u', v', 1)^T$ by the **inverse** transformation ($H^{-1}$ when warping to BEV, or $(H^{-1})^{-1} = H$ when warping back to perspective) to find the exact floating-point coordinates $(u, v)$ in the **input** image where that pixel came from.
3. If $(u, v)$ falls outside the boundaries of the input image ($u < 0$, $u \ge 960$, $v < 0$, or $v \ge 540$), OpenCV fills the output pixel with **black $(0, 0, 0)$**. (This is why the top-down BEV image has black triangular corners on the bottom-left and bottom-right—those regions lie outside the camera's triangular field of view!)

#### How Bilinear Interpolation (`cv2.INTER_LINEAR`) Works
When backward mapping computes the source location $(u, v)$, the result is almost never a whole integer—for example, it might land at $(u, v) = (412.3, 389.7)$, right in between four neighboring integer pixels!

Let $u_0 = \lfloor u \rfloor$ and $v_0 = \lfloor v \rfloor$ be the top-left integer neighbor, with fractional offsets $\alpha_u = u - u_0 \in [0, 1)$ and $\alpha_v = v - v_0 \in [0, 1)$. `cv2.INTER_LINEAR` blends the color intensities $I$ of the **4 surrounding integer pixels** using a weighted average based on how close $(u, v)$ is to each corner:
$$I(u, v) = (1 - \alpha_u)(1 - \alpha_v) \cdot I(u_0, v_0) + \alpha_u (1 - \alpha_v) \cdot I(u_0 + 1, v_0) + (1 - \alpha_u)\alpha_v \cdot I(u_0, v_0 + 1) + \alpha_u \alpha_v \cdot I(u_0 + 1, v_0 + 1)$$
This ensures smooth, anti-aliased lane markings in the Bird's-Eye View even where the distant road surface is stretched significantly.

---

## 5. Summary Reference Table of Methods in `PerspectiveTransformer`

| Method | Lines | Mathematical Operation | Inputs | Outputs | Excluded / Bypassed When... |
| :--- | :--- | :--- | :--- | :--- | :--- |
| [`__init__`](../tools/lane/baseline/lane_detection/perspective.py#L76-L80) | 76–80 | Initializes config, precomputes $K$, $H$, and $H^{-1}$ | `Optional[PerspectiveConfig]` | Instance attributes | Never bypassed (runs once on instantiation). |
| [`compute_intrinsic_matrix`](../tools/lane/baseline/lane_detection/perspective.py#L82-L106) | 82–106 | Trigonometric focal length $f = \frac{W}{2\tan(\text{FOV}/2)}$ and center $(c_x, c_y)$ | `img_width`, `img_height`, `fov_deg` | $3 \times 3$ matrix $K$ (`float64`) | Always computed at init, but **result $K$ is unused** if both `enable_undistort=False` and `use_extrinsics=False`. |
| [`undistort`](../tools/lane/baseline/lane_detection/perspective.py#L108-L124) | 108–124 | Brown-Conrady radial/tangential polynomial lens correction | `img_bgr`, $K$, `dist_coeffs` | Undistorted `img_bgr` | **Bypassed (returns input unchanged)** when `enable_undistort=False` (default). |
| [`project_ground_to_image`](../tools/lane/baseline/lane_detection/perspective.py#L126-L165) | 126–165 | 3D translation + pitch rotation ($\alpha$) + pinhole division ($X_c/Z_c, Y_c/Z_c$) | `ground_points_xy` $(N \times 2)$ | Pixel coordinates $(u, v)$ $(N \times 2)$ | **Excluded from pipeline** when `use_extrinsics=False` (default). |
| [`compute_homography_trapezoid`](../tools/lane/baseline/lane_detection/perspective.py#L167-L174) | 167–174 | 8-DoF Direct Linear Transform (DLT) on hardcoded `src_points` $\leftrightarrow$ `dst_points` | `src_points`, `dst_points` | $(H, H^{-1})$ | **Excluded** when `use_extrinsics=True`. |
| [`compute_homography_extrinsics`](../tools/lane/baseline/lane_detection/perspective.py#L176-L197) | 176–197 | Projects metric ground box to image plane, then solves 8-DoF DLT to `dst_points` | `bev_x_*`, `bev_y_*`, extrinsics, $K$, `dst_points` | $(H, H^{-1})$ | **Excluded** when `use_extrinsics=False` (default). |
| [`compute_homography`](../tools/lane/baseline/lane_detection/perspective.py#L199-L208) | 199–208 | Dispatcher selecting between trapezoid or extrinsics homography | `config.use_extrinsics` | $(H, H^{-1})$ | Branches are mutually exclusive. |
| [`warp_to_bev`](../tools/lane/baseline/lane_detection/perspective.py#L209-L233) | 209–233 | Optional undistortion + inverse-mapped projective warp with bilinear interpolation | Perspective `img_bgr` | Top-down `bev_img` | Raises `ValueError` if `img_bgr` is `None` or empty. |
| [`warp_to_perspective`](../tools/lane/baseline/lane_detection/perspective.py#L235-L256) | 235–256 | Inverse-mapped projective warp using $H^{-1}$ with bilinear interpolation | Top-down `bev_img` | Perspective `persp_img` | Raises `ValueError` if `bev_img` is `None` or empty; never calls `undistort`. |
