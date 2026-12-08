# Mathematical Foundations of `perspective.py`: Pinhole Geometry, Trapezoid Derivation, and Homography (IPM)

This document details every mathematical step implemented in [`lane_detection/perspective.py`](../tools/lane/baseline/lane_detection/perspective.py) and how the default 4-point trapezoid (`use_extrinsics=False`) and analytical camera extrinsics (`use_extrinsics=True`) are derived from the CARLA sensor setup in [`01_registra.py`](../tools/camera/01_registra.py).

---

## 1. Execution Flow of [`perspective.py`](../tools/lane/baseline/lane_detection/perspective.py)

```mermaid
flowchart LR
    A["PerspectiveConfig<br/>(960x540, FOV=66.1°,<br/>x=1.5m, z=1.7m, pitch=-8°)"] --> B["compute_intrinsic_matrix()<br/>3x3 Pinhole Matrix K"]
    A --> C["compute_homography()<br/>Default: 4-Point Trapezoid DLT<br/>(H and H_inv)"]
    D["Raw Camera Frame<br/>img_bgr (960x540)"] --> E["undistort()<br/>No-op bypass in CARLA<br/>(enable_undistort=False)"]
    B --> E
    E --> F["warp_to_bev()<br/>cv2.warpPerspective with H"]
    C --> F
    F --> G["Bird's-Eye View (BEV)<br/>Top-Down Metric Image"]
```

When `PerspectiveTransformer()` is initialized with default parameters:
1. **[`compute_intrinsic_matrix()`](../tools/lane/baseline/lane_detection/perspective.py#L75-L98)** builds the $3 \times 3$ pinhole camera matrix $K$.
2. **[`compute_homography()`](../tools/lane/baseline/lane_detection/perspective.py#L195-L203)** calls [`compute_homography_trapezoid()`](../tools/lane/baseline/lane_detection/perspective.py#L164-L171) (since `use_extrinsics=False` by default) to solve for the $3 \times 3$ Homography matrix $H$ and its inverse $H^{-1}$ from the 4 trapezoid corners (`src_points`) and 4 rectangle corners (`dst_points`).
3. On each camera frame, **[`warp_to_bev(img_bgr)`](../tools/lane/baseline/lane_detection/perspective.py#L205-L229)** calls [`undistort(img_bgr)`](../tools/lane/baseline/lane_detection/perspective.py#L100-L115) (which returns the image untouched in CARLA) and transforms the perspective road view into the top-down Bird's-Eye View (BEV) using $H$.

---

## 2. Step 1: Pinhole Camera Model & Intrinsic Matrix $K$

A pinhole camera projects a 3D point $P_c = (X_c, Y_c, Z_c)^T$ expressed in the **camera's optical coordinate system** ($X_c$ right, $Y_c$ down, $Z_c$ forward along the optical axis) onto 2D homogeneous pixel coordinates $p = (u, v, 1)^T$:

$$Z_c \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = K \begin{bmatrix} X_c \\ Y_c \\ Z_c \end{bmatrix} = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} X_c \\ Y_c \\ Z_c \end{bmatrix}$$

Expanding this matrix multiplication gives the perspective projection equations:

$$u = f_x \frac{X_c}{Z_c} + c_x, \qquad v = f_y \frac{Y_c}{Z_c} + c_y$$

### Numerical Computation in [`compute_intrinsic_matrix()`](../tools/lane/baseline/lane_detection/perspective.py#L75-L98)
From `01_registra.py`, the RGB camera is configured with:
* Image width $W = 960\text{ px}$
* Image height $H_{\text{img}} = 540\text{ px}$
* Horizontal Field of View $\text{FOV} = 66.1^\circ$ (matching the physical Orbbec Astra Pro Plus camera on the Yahboom ROSMASTER R2)

1. **Optical Center $(c_x, c_y)$:** Located at the geometric center of the sensor:
   $$c_x = \frac{W}{2} = \frac{960}{2} = 480.0\text{ px}, \qquad c_y = \frac{H_{\text{img}}}{2} = \frac{540}{2} = 270.0\text{ px}$$

2. **Focal Length $(f_x = f_y)$:** By trigonometry of the horizontal viewing frustum (half-width $W/2$ subtends half-angle $\text{FOV}/2$):
   $$\tan\left(\frac{\text{FOV}}{2}\right) = \frac{W / 2}{f_x} \implies f_x = f_y = \frac{W}{2 \tan\left(\frac{\text{FOV} \cdot \pi}{360}\right)}$$
   Substituting $W = 960$ and $\text{FOV} = 66.1^\circ$ ($\text{FOV}/2 = 33.05^\circ = 0.57683\text{ rad}$):
   $$f_x = f_y = \frac{960}{2 \times \tan(33.05^\circ)} = \frac{480}{0.65065} = \mathbf{737.725\text{ px}}$$

This produces the exact intrinsic matrix stored in `self.camera_matrix`:

$$K = \begin{bmatrix} 737.72496 & 0 & 480.0 \\ 0 & 737.72496 & 270.0 \\ 0 & 0 & 1.0 \end{bmatrix}$$

> [!NOTE]
> **Why `undistort()` is bypassed in CARLA (`enable_undistort = False`):**
> Real physical lenses introduce radial distortion ($k_1, k_2, k_3$) and tangential decentering distortion ($p_1, p_2$). CARLA's `sensor.camera.rgb` renders an ideal mathematical pinhole projection with zero distortion ($D = [0, 0, 0, 0, 0]$). Keeping `undistort()` in the code behind `if not self.config.enable_undistort: return img_bgr` costs zero CPU time in simulation while allowing immediate activation on the Yahboom R2 robot once calibrated with a checkerboard (`cv2.calibrateCamera`).

---

## 3. Step 2: Camera Extrinsics & Ground-Plane Geometry ($Z = 0$)

Inverse Perspective Mapping (IPM) relies on the **planar ground assumption**: the road surface ahead of the vehicle lies on the flat plane $Z_{\text{road}} = 0$.

From `01_registra.py`, the camera is mounted on the car at:
* Longitudinal position forward from vehicle center: $x_{\text{cam}} = 1.5\text{ m}$
* Lateral offset from vehicle centerline: $y_{\text{cam}} = 0.0\text{ m}$ (dead center)
* Height above the ground plane: $z_{\text{cam}} = 1.7\text{ m}$
* Pitch angle: $\theta_{\text{pitch}} = -8.0^\circ$ (tilted downward toward the road by $\alpha = -\theta_{\text{pitch}} = +8.0^\circ$)

### Transforming a 3D Road Point $(X_{\text{road}}, Y_{\text{road}}, 0)$ to Image Pixels $(u, v)$
Consider any point on the road surface at longitudinal distance $X_{\text{road}}$ ahead of the vehicle center and lateral offset $Y_{\text{road}}$ to the right ($Z_{\text{road}} = 0$):

1. **Translation relative to the camera mounting point $(x_{\text{cam}}, y_{\text{cam}}, z_{\text{cam}})$:**
   $$\Delta X = X_{\text{road}} - x_{\text{cam}} = X_{\text{road}} - 1.5, \qquad \Delta Y = Y_{\text{road}} - y_{\text{cam}} = Y_{\text{road}}$$
   Since the camera is at height $z_{\text{cam}} = 1.7\text{ m}$ above the road, the road point lies $1.7\text{ m}$ *below* the camera.

2. **Rotation by the downward pitch angle $\alpha = 8.0^\circ$ into the OpenCV optical frame $(X_c, Y_c, Z_c)$:**
   Rotating the viewing ray by the downward tilt $\alpha = 8.0^\circ$ ($\cos 8^\circ = 0.99027$, $\sin 8^\circ = 0.13917$, $\tan 8^\circ = 0.14054$):
   $$\begin{aligned}
   X_c &= \Delta Y = Y_{\text{road}} \\
   Y_c &= -\Delta X \sin\alpha + z_{\text{cam}} \cos\alpha \\
   Z_c &= \Delta X \cos\alpha + z_{\text{cam}} \sin\alpha
   \end{aligned}$$

3. **Projection onto pixel coordinates $(u, v)$ (implemented in [`project_ground_to_image()`](../tools/lane/baseline/lane_detection/perspective.py#L117-L162)):**
   $$u = c_x + f_x \frac{Y_{\text{road}}}{\Delta X \cos\alpha + z_{\text{cam}} \sin\alpha}, \qquad v = c_y + f_y \frac{-\Delta X \sin\alpha + z_{\text{cam}} \cos\alpha}{\Delta X \cos\alpha + z_{\text{cam}} \sin\alpha}$$

---

## 4. Step 3: How We Derived the Exact 4-Point Trapezoid (`src_points`)

A common mistake in classical lane detection is picking 4 trapezoid points by rough visual guesswork. If the trapezoid is not symmetric around $c_x$ or if its left and right edges do not converge at the camera's true **horizon vanishing point**, parallel straight lanes on the road will warp into skewed or curved lines in Bird's-Eye View.

Here is the exact mathematical derivation used to define `src_points` in [`perspective.py`](../tools/lane/baseline/lane_detection/perspective.py#L40-L50):

### 4.1 Finding the Vanishing Point (Horizon Line $v_\infty$)
As a road point moves infinitely far ahead ($\Delta X \to \infty$) along any line of constant lateral offset $Y_{\text{road}}$:

$$u_\infty = \lim_{\Delta X \to \infty} u = c_x = \mathbf{480.0\text{ px}}$$

$$v_\infty = \lim_{\Delta X \to \infty} v = c_y - f_y \tan\alpha = 270.0 - 737.725 \times \tan(8.0^\circ) = 270.0 - 103.68 = \mathbf{166.32\text{ px}}$$

Every longitudinal line parallel to the vehicle's heading on the flat road ($Z=0$) converges to the exact vanishing point:
$$(u_\infty, v_\infty) = (480.0, \, 166.32)\text{ px}$$

### 4.2 The Perspective Width Law Along the Road
Notice that if we subtract $v_\infty = c_y - f_y \tan\alpha$ from $v$:

$$v - v_\infty = f_y \left(\frac{-\Delta X \sin\alpha + z_{\text{cam}} \cos\alpha}{Z_c} + \frac{\sin\alpha}{\cos\alpha}\right) = \frac{f_y \, z_{\text{cam}}}{Z_c \cos\alpha} \implies \frac{f_y}{Z_c} = \frac{\cos\alpha}{z_{\text{cam}}} (v - v_\infty)$$

Substituting this directly into the horizontal pixel equation $u - c_x = f_x \frac{Y_{\text{road}}}{Z_c}$ (with $f_x = f_y$) yields a fundamental linear relationship:

$$\boxed{\Delta u(v) = u - c_x = Y_{\text{road}} \cdot \frac{\cos\alpha}{z_{\text{cam}}} \cdot (v - v_\infty)}$$

This equation tells us two critical facts:
1. At any image row $v$, the horizontal pixel distance $\Delta u(v)$ from the image center $c_x = 480$ is **strictly proportional to $(v - v_\infty)$**.
2. Therefore, between any bottom row $v_{\text{bottom}}$ and top row $v_{\text{top}}$, the top half-width $\Delta u_{\text{top}}$ and bottom half-width $\Delta u_{\text{bottom}}$ of the trapezoid **must** obey the vanishing-point ratio:
   $$\frac{\Delta u_{\text{top}}}{\Delta u_{\text{bottom}}} = \frac{v_{\text{top}} - v_\infty}{v_{\text{bottom}} - v_\infty}$$

### 4.3 Choosing the Bottom Edge ($v_{\text{bottom}} = 539.0\text{ px}$)
* We place the bottom edge of the trapezoid at the lowest valid pixel row of the $960 \times 540$ image:
  $$v_{\text{bottom}} = \mathbf{539.0\text{ px}}$$
* What longitudinal ground distance $X_{\text{near}}$ does $v = 539.0$ correspond to?
  The vertical viewing angle below the optical axis is $\beta_{\text{bottom}} = \arctan\left(\frac{539.0 - 270.0}{737.725}\right) = 20.03^\circ$. Adding the $8.0^\circ$ camera pitch gives a total depression angle of $28.03^\circ$ below horizontal:
  $$\Delta X_{\text{near}} = \frac{z_{\text{cam}}}{\tan(8.0^\circ + 20.03^\circ)} = \frac{1.7}{\tan(28.03^\circ)} = 3.19\text{ m} \implies X_{\text{near}} = 1.5 + 3.19 = \mathbf{4.69\text{ m}}$$
* In our CARLA frames, the left dashed lane line and right solid lane line at $v = 539$ sit at $u_{\text{left}} \approx 84\text{ px}$ and $u_{\text{right}} \approx 875\text{ px}$ ($\Delta u \approx \pm 395.5\text{ px}$, which corresponds to $Y_{\text{lane}} = \pm 1.82\text{ m}$, or a standard $3.64\text{ m}$ lane width).
* To enclose both lane lines plus their full painted thickness and a safety margin, we set the ground corridor half-width to **$Y_w = \pm 2.0\text{ m}$** ($4.0\text{ m}$ total width). Plugging $Y_w = 2.0\text{ m}$ and $v_{\text{bottom}} = 539.0$ into our boxed formula:
  $$\Delta u_{\text{bottom}} = 2.0 \times \frac{\cos(8.0^\circ)}{1.7} \times (539.0 - 166.32) = 2.0 \times 0.5825 \times 372.68 = \mathbf{434.2\text{ px}} \approx \mathbf{434.0\text{ px}}$$
* This gives our two bottom trapezoid corners:
  * **Bottom-Left:** $u_{\text{BL}} = 480.0 - 434.0 = \mathbf{46.0\text{ px}} \implies \mathbf{[46.0, \, 539.0]}$
  * **Bottom-Right:** $u_{\text{BR}} = 480.0 + 434.0 = \mathbf{914.0\text{ px}} \implies \mathbf{[914.0, \, 539.0]}$

### 4.4 Choosing the Top Edge ($v_{\text{top}} = 275.0\text{ px}$)
* Initially, we tested $v_{\text{top}} = 330.0\text{ px}$, which corresponds to $X_{\text{far}} = 9.07\text{ m}$ ($4.38\text{ m}$ of longitudinal road). Because dashed lane segments in CARLA have $\sim 4.5\text{ m}$ gaps between dashes, a $4.38\text{ m}$ lookahead occasionally fell entirely inside a gap between dashes.
* Moving the top edge up to **$v_{\text{top}} = 275.0\text{ px}$** gives a depression angle of $8.0^\circ + \arctan\left(\frac{275.0 - 270.0}{737.725}\right) = 8.388^\circ$:
  $$\Delta X_{\text{far}} = \frac{1.7}{\tan(8.388^\circ)} = 11.53\text{ m} \implies X_{\text{far}} = 1.5 + 11.53 = \mathbf{13.03\text{ m}}$$
  This captures **$13.03 - 4.69 = 8.34\text{ m}$** of road ahead—nearly double the previous range—ensuring dashed lane markings remain visible across gaps.
* Using the vanishing-point ratio, the top half-width $\Delta u_{\text{top}}$ for the exact same $Y_w = \pm 2.0\text{ m}$ corridor at $v_{\text{top}} = 275.0$ is:
  $$\Delta u_{\text{top}} = \Delta u_{\text{bottom}} \cdot \frac{v_{\text{top}} - v_\infty}{v_{\text{bottom}} - v_\infty} = 434.0 \times \frac{275.0 - 166.32}{539.0 - 166.32} = 434.0 \times \frac{108.68}{372.68} = 434.0 \times 0.29162 = \mathbf{126.56\text{ px}} \approx \mathbf{126.5\text{ px}}$$
* This gives our two top trapezoid corners:
  * **Top-Right:** $u_{\text{TR}} = 480.0 + 126.5 = \mathbf{606.5\text{ px}} \implies \mathbf{[606.5, \, 275.0]}$
  * **Top-Left:** $u_{\text{TL}} = 480.0 - 126.5 = \mathbf{353.5\text{ px}} \implies \mathbf{[353.5, \, 275.0]}$

---

## 5. Step 4: Destination Rectangle (`dst_points`) & Metric Scale Factors

We map the 4 trapezoid corners (`src_points`) to a centered rectangle (`dst_points`) spanning the full vertical height $v_{\text{bev}} \in [0, 540]$ and the central horizontal band $u_{\text{bev}} \in [240, 720]$ (width $480\text{ px}$, centered at $c_x = 480$):

| Corner Index | Role | Ground Coordinates $(X_{\text{road}}, Y_{\text{road}})$ | Perspective `src_points` $(u, v)$ | BEV `dst_points` $(u_{\text{bev}}, v_{\text{bev}})$ |
| :---: | :--- | :---: | :---: | :---: |
| **0** | **Bottom-Left** | $(4.69\text{ m}, \, -2.00\text{ m})$ | `[46.0, 539.0]` | `[240.0, 540.0]` |
| **1** | **Bottom-Right** | $(4.69\text{ m}, \, +2.00\text{ m})$ | `[914.0, 539.0]` | `[720.0, 540.0]` |
| **2** | **Top-Right** | $(13.03\text{ m}, \, +2.00\text{ m})$ | `[606.5, 275.0]` | `[720.0, 0.0]` |
| **3** | **Top-Left** | $(13.03\text{ m}, \, -2.00\text{ m})$ | `[353.5, 275.0]` | `[240.0, 0.0]` |

### Resulting Metric Conversion Factors ($S_x, S_y$)
Because the $4.0\text{ m}$ wide by $8.34\text{ m}$ long rectangular patch of road is mapped linearly into a $480\text{ px} \times 540\text{ px}$ rectangle in BEV:
* **Lateral scale factor ($S_x$):**
  $$S_x = \frac{2 \cdot Y_w}{720.0 - 240.0} = \frac{4.0\text{ m}}{480\text{ px}} = \mathbf{0.008333\text{ m/px}} \quad (120\text{ px per meter})$$
  *(Check: a $3.64\text{ m}$ wide CARLA lane spans $3.64 \times 120 = 437\text{ px}$ in BEV, placing the left lane at $u_{\text{bev}} = 480 - 218.5 = \mathbf{261.5\text{ px}}$ and the right lane at $u_{\text{bev}} = 480 + 218.5 = \mathbf{698.5\text{ px}}$!)*
* **Longitudinal scale factor ($S_y$):**
  $$S_y = \frac{X_{\text{far}} - X_{\text{near}}}{540.0 - 0.0} = \frac{13.03 - 4.69\text{ m}}{540\text{ px}} = \frac{8.34\text{ m}}{540\text{ px}} = \mathbf{0.015444\text{ m/px}} \quad (64.75\text{ px per meter})$$

*(Diagnostic BEV overlay outputs can be regenerated locally with `scripts/test_bev_and_filter.py`.)*

---

## 6. Step 5: Direct Linear Transform (DLT) & Homography Matrix $H$

In [`compute_homography_trapezoid()`](../tools/lane/baseline/lane_detection/perspective.py#L164-L171), OpenCV's `cv2.getPerspectiveTransform(src_points, dst_points)` computes the $3 \times 3$ planar Homography matrix $H$:

$$s \begin{bmatrix} u_{\text{bev}} \\ v_{\text{bev}} \\ 1 \end{bmatrix} = H \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = \begin{bmatrix} h_{11} & h_{12} & h_{13} \\ h_{21} & h_{22} & h_{23} \\ h_{31} & h_{32} & h_{33} \end{bmatrix} \begin{bmatrix} u \\ v \\ 1 \end{bmatrix}$$

### How `cv2.getPerspectiveTransform` Solves for $H$
Dividing the first two rows by the third row ($s = h_{31} u + h_{32} v + h_{33}$, with scale fixed by setting $h_{33} = 1$) gives the non-homogeneous projective equations:

$$u_{\text{bev}} = \frac{h_{11} u + h_{12} v + h_{13}}{h_{31} u + h_{32} v + 1}, \qquad v_{\text{bev}} = \frac{h_{21} u + h_{22} v + h_{23}}{h_{31} u + h_{32} v + 1}$$

Multiplying both sides by the denominator $(h_{31} u + h_{32} v + 1)$ rearranges each correspondence $(u_i, v_i) \leftrightarrow (u_{\text{bev},i}, v_{\text{bev},i})$ into **two linear equations** in the 8 unknown matrix entries $(h_{11}, h_{12}, h_{13}, h_{21}, h_{22}, h_{23}, h_{31}, h_{32})$:

$$\begin{aligned}
u_i h_{11} + v_i h_{12} + h_{13} - u_i u_{\text{bev},i} h_{31} - v_i u_{\text{bev},i} h_{32} &= u_{\text{bev},i} \\
u_i h_{21} + v_i h_{22} + h_{23} - u_i v_{\text{bev},i} h_{31} - v_i v_{\text{bev},i} h_{32} &= v_{\text{bev},i}
\end{aligned}$$

Stacking these 2 equations across our $i = 0, 1, 2, 3$ trapezoid-to-rectangle corner pairs produces a determined $8 \times 8$ linear system $A \mathbf{h} = \mathbf{b}$:

$$\begin{bmatrix}
u_0 & v_0 & 1 & 0 & 0 & 0 & -u_0 u'_0 & -v_0 u'_0 \\
0 & 0 & 0 & u_0 & v_0 & 1 & -u_0 v'_0 & -v_0 v'_0 \\
u_1 & v_1 & 1 & 0 & 0 & 0 & -u_1 u'_1 & -v_1 u'_1 \\
0 & 0 & 0 & u_1 & v_1 & 1 & -u_1 v'_1 & -v_1 v'_1 \\
u_2 & v_2 & 1 & 0 & 0 & 0 & -u_2 u'_2 & -v_2 u'_2 \\
0 & 0 & 0 & u_2 & v_2 & 1 & -u_2 v'_2 & -v_2 v'_2 \\
u_3 & v_3 & 1 & 0 & 0 & 0 & -u_3 u'_3 & -v_3 u'_3 \\
0 & 0 & 0 & u_3 & v_3 & 1 & -u_3 v'_3 & -v_3 v'_3
\end{bmatrix}
\begin{bmatrix} h_{11} \\ h_{12} \\ h_{13} \\ h_{21} \\ h_{22} \\ h_{23} \\ h_{31} \\ h_{32} \end{bmatrix}
=
\begin{bmatrix} u'_0 \\ v'_0 \\ u'_1 \\ v'_1 \\ u'_2 \\ v'_2 \\ u'_3 \\ v'_3 \end{bmatrix}$$

### Exact Numerical Matrices Computed by `perspective.py`
Solving this $8 \times 8$ system for our trapezoid yields:

$$H = \begin{bmatrix}
-1.23831 & -2.88470 & 1074.38891 \\
0.00000 & -4.58034 & 1259.59368 \\
0.00000 & -0.00601 & 1.00000
\end{bmatrix}, \qquad
H^{-1} = \begin{bmatrix}
0.52708 & -0.62980 & 227.00000 \\
0.00000 & -0.21832 & 275.00000 \\
0.00000 & -0.00131 & 1.00000
\end{bmatrix}$$

> [!TIP]
> **Why $h_{21} = 0$ and $h_{31} = 0$ in $H$:**
> Notice that the first column of $H$ has zeros in rows 2 and 3 ($h_{21} = 0, h_{31} = 0$). That happens specifically because our trapezoid has horizontal top and bottom bases ($v = 275$ and $v = 539$) and is symmetric around $c_x = 480$. As a result, the BEV row coordinate $v_{\text{bev}}$ depends **only** on the perspective row $v$ (independent of $u$), guaranteeing that horizontal scanlines in the camera frame remain horizontal scanlines in Bird's-Eye View!

---

## 7. Step 6: Inverse Mapping & Bilinear Warping (`warp_to_bev`)

When [`warp_to_bev(img_bgr)`](../tools/lane/baseline/lane_detection/perspective.py#L205-L229) calls:
```python
bev_img = cv2.warpPerspective(
    undistorted,
    self.homography_matrix,
    (self.config.img_width, self.config.img_height),
    flags=cv2.INTER_LINEAR,
)
```
OpenCV does not push forward each source pixel $(u, v) \to (u_{\text{bev}}, v_{\text{bev}})$ (which would leave unpainted holes in the stretched far-field of the BEV image). Instead, for **every integer pixel $(u_{\text{bev}}, v_{\text{bev}})$** in the $960 \times 540$ destination BEV canvas:

1. **Back-Projection via $H^{-1}$:** It computes the exact continuous sub-pixel coordinate $(u, v)$ in the source perspective image:
   $$\begin{bmatrix} x' \\ y' \\ w' \end{bmatrix} = H^{-1} \begin{bmatrix} u_{\text{bev}} \\ v_{\text{bev}} \\ 1 \end{bmatrix}, \qquad u = \frac{x'}{w'}, \quad v = \frac{y'}{w'}$$
2. **Bounds Check:** If $(u, v)$ falls outside $[0, 960) \times [0, 540)$ (which occurs in the bottom-left and bottom-right triangles of the BEV canvas that lie outside the camera's $66.1^\circ$ viewing cone), OpenCV sets the pixel to `(0, 0, 0)`.
3. **Bilinear Interpolation (`cv2.INTER_LINEAR`):** For valid sub-pixel coordinates $(u, v)$, OpenCV takes the weighted average of the 4 surrounding integer pixels $(\lfloor u \rfloor, \lfloor v \rfloor)$, $(\lfloor u \rfloor + 1, \lfloor v \rfloor)$, $(\lfloor u \rfloor, \lfloor v \rfloor + 1)$, and $(\lfloor u \rfloor + 1, \lfloor v \rfloor + 1)$, producing a smooth, continuous top-down road image.
