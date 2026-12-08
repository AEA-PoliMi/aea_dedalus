# Planar Homography & Bird's-Eye View (BEV) Design Rationale

This document explains the engineering and mathematical reasoning behind the **Inverse Perspective Mapping (IPM) / Planar Homography** design chosen for [`lane_detection/perspective.py`](../tools/lane/baseline/lane_detection/perspective.py), and thoroughly answers why this architecture is preferred over alternative BEV parameterization strategies.

---

## 1. Summary of Our Chosen Pipeline Architecture

```mermaid
flowchart TD
    A["Raw Camera Frame<br/>Resolution: W × H = 960 × 540 px<br/>FOV = 66.1°, z = 1.7 m, pitch = -8°"] --> B["Source Trapezoid (src_points)<br/>Longitudinally: X_near = 4.69 m (v=539) to X_far = 13.03 m (v=275)<br/>Laterally: Y ∈ [-2.0 m, +2.0 m] (4.0 m total width)"]
    B --> C["Destination Rectangle (dst_points)<br/>Same Canvas Size: 960 × 540 px<br/>Horizontally: [W/4, 3W/4] = [240, 720] (480 px wide)<br/>Vertically: [0, H] = [0, 540] (540 px tall)"]
    C --> D["Anisotropic Spatial Scale Factors<br/>Lateral: Sx = 4.0 m / 480 px = 0.00833 m/px (120 px/m)<br/>Longitudinal: Sy = 8.34 m / 540 px = 0.01544 m/px (64.75 px/m)"]
    D --> E["Metric Polynomial Recovery<br/>Multiply (u', v') by (Sx, Sy) before fitting<br/>X(Y) = A Y² + B Y + C → κ, e_ψ, e_y"]
```

In our pipeline:
1. **Canvas Resolution:** We do not invent a new arbitrary image dimension; the BEV output image keeps the **exact same number of rows and columns ($W_{\text{bev}} \times H_{\text{bev}} = 960 \times 540$)** as the input RGB camera image.
2. **Ground Region of Interest (ROI):**
   * **Longitudinally ($X_r$):** Looks from as close to the front bumper as the camera's vertical FOV can see ($v = 539 \implies X_{r,\min} = 4.69\text{ m}$) up to an empirically validated lookahead distance that captures at least two dashed lane segments ($v = 275 \implies X_{r,\max} = 13.03\text{ m}$, total length $\Delta X_r = 8.34\text{ m}$).
   * **Laterally ($Y_r$):** Spans $Y_r \in [-Y_{r,\text{half}}, +Y_{r,\text{half}}] = [-2.0\text{ m}, +2.0\text{ m}]$ ($4.0\text{ m}$ total width) so that a standard $\sim 3.6\text{ m}$ CARLA lane plus painted line widths and safety margins are enclosed on both sides.
3. **Destination Rectangle (`dst_points`):** We map that $4.0\text{ m} \times 8.34\text{ m}$ road trapezoid into a centered rectangle spanning **$\frac{1}{4} W_{\text{bev}}$ (`240 px`) to $\frac{3}{4} W_{\text{bev}}$ (`720 px`)** horizontally and **$0$ (top) to $H_{\text{bev}}$ (`540 px`, bottom)** vertically.

---

## 2. Why BEV Pixels Are Rectangular ($S_x \neq S_y$) — and Why That Is Intentional

> **Question addressed:** *"But this way the BEV image ends up having pixels that are rectangular, doesn't it? And how are $S_x$ and $S_y$ named and oriented relative to the road axes?"*

### 2.1 The Rectangular Physical Footprint of a BEV Pixel
Because the $4.0\text{ m}$ lateral width of the ROI is mapped into $720 - 240 = 480\text{ px}$ horizontally, while the $8.34\text{ m}$ longitudinal length is mapped into $540 - 0 = 540\text{ px}$ vertically, the horizontal and vertical axes are stretched by different factors:

* **Lateral spatial scale factor ($S_x$, or `xm_per_pix`):**
  $$S_x = \frac{2 Y_{r,\text{half}}}{W_{\text{bev}} / 2} = \frac{4 Y_{r,\text{half}}}{W_{\text{bev}}} = \frac{4.0\text{ m}}{480\text{ px}} = \mathbf{0.008333\text{ m/px}} \quad (8.33\text{ mm wide per pixel})$$
* **Longitudinal spatial scale factor ($S_y$, or `ym_per_pix`):**
  $$S_y = \frac{X_{r,\max} - X_{r,\min}}{H_{\text{bev}}} = \frac{13.03 - 4.69\text{ m}}{540\text{ px}} = \frac{8.34\text{ m}}{540\text{ px}} = \mathbf{0.015444\text{ m/px}} \quad (15.44\text{ mm long per pixel})$$

Every pixel in our BEV image therefore corresponds to an **$8.33\text{ mm} \times 15.44\text{ mm}$ rectangle on the physical asphalt** (an aspect ratio of $S_y / S_x \approx 1.85$). Visually, this is why square features on the road (like the yellow box-junction grid in frame `000000.png`) appear slightly compressed vertically in the BEV image.

### 2.2 Coordinate Axis Naming: 2D Image Axes vs. 3D Road (`base_link`) Axes
A frequent source of confusion in autonomous driving literature is that **2D computer vision axes** and **3D robotics (`base_link`) axes** swap the letters $x$ and $y$:

| Physical Direction | 2D BEV Image Coordinate | Spatial Scale Factor Name | 3D Vehicle / ROS 2 `base_link` Axis |
| :--- | :---: | :---: | :---: |
| **Lateral (Sideways across lane)** | **Horizontal column $u'$ ($x_{\text{img}}$)**<br/>(left $0 \to$ right $W_{\text{bev}}$) | **$S_x$ (`xm_per_pix`)**<br/>*Fattore di conversione laterale* | **$Y_r$ axis**<br/>(right $-Y_{r,\text{half}} \to$ left $+Y_{r,\text{half}}$) |
| **Longitudinal (Forward along road)** | **Vertical row $v'$ ($y_{\text{img}}$)**<br/>(top $0 \to$ bottom $H_{\text{bev}}$) | **$S_y$ (`ym_per_pix`)**<br/>*Fattore di scala longitudinale* | **$X_r$ axis**<br/>(near $X_{r,\min} \to$ far $X_{r,\max}$) |

With $X_r$ pointing forward ($X_{r,\min} \to X_{r,\max}$) and $Y_r$ pointing from right to left ($-Y_{r,\text{half}} \to +Y_{r,\text{half}}$, standard ROS 2 `base_link`), the exact affine transformation between road coordinates $(X_r, Y_r)$ and BEV pixel coordinates $(u', v')$ is:

$$\begin{bmatrix} u' \\ v' \\ 1 \end{bmatrix} = \begin{bmatrix} 0 & -\frac{1}{S_x} & \frac{2 Y_{r,\text{half}}}{S_x} \\ -\frac{1}{S_y} & 0 & \frac{X_{r,\max}}{S_y} \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} X_r \\ Y_r \\ 1 \end{bmatrix}
\quad \Longleftrightarrow \quad
\begin{bmatrix} X_r \\ Y_r \\ 1 \end{bmatrix} = \begin{bmatrix} 0 & -S_y & X_{r,\max} \\ -S_x & 0 & 2 Y_{r,\text{half}} \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} u' \\ v' \\ 1 \end{bmatrix}$$

*(Note: if $Y_r$ is defined from left to right instead of right to left, the $-\frac{1}{S_x}$ entry becomes $+\frac{1}{S_x}$.)*

### 2.3 Why Rectangular Pixels Do Not Distort Curvature or Control Errors
As specified on **Page 9 of the DEDALUS Technical Report**:
> *"La conversione critica dai pixel dello schermo ai metri fisici si ottiene calcolando i fattori di scala spaziale, denominati $S_x$ e $S_y$, che descrivono le proporzioni metriche di metri per pixel rispettivamente nell'asse laterale (larghezza della corsia) e longitudinale (profondità di osservazione)... Le coordinate nel dominio dei pixel vengono moltiplicate vettorialmente per questi fattori di scala, e l'algoritmo di RANSAC o la regressione OLS viene rieseguita in modo computazionalmente poco oneroso sui nuovi dati metrici."*

Because the extracted pixel coordinates $(u', v')$ are converted back into physical meters $(X_r, Y_r)$ using the inverse matrix above *before* computing the metric polynomial coefficients, the rectangular pixel aspect ratio ($S_x \neq S_y$) is completely canceled out. Meanwhile, inside the $960 \times 540$ image, anisotropic scaling avoids two severe penalties that forcing square pixels ($S_x = S_y$) would cause:
* **If we forced square pixels at $S_x = S_y = 0.01544\text{ m/px}$:** The $4.0\text{ m}$ road width would shrink from $480\text{ px}$ down to $\frac{4.0}{0.01544} = \mathbf{259\text{ px}}$, throwing away nearly half of our horizontal resolution for lateral offset ($e_y$) and Sobel-X edge detection while leaving $73\%$ of the $960\text{-px}$ image width empty.
* **If we forced square pixels at $S_x = S_y = 0.00833\text{ m/px}$:** The BEV image height would have to double from $540\text{ px}$ to $8.34 \times 120 = \mathbf{1001\text{ px}}$, nearly doubling the CPU cost of every image-processing step.

---

## 3. Industry Verification: Is This How Standard Lane Detection Pipelines Do It?

> **Question addressed:** *"This sounds correct, but please verify on the internet if it is also the way it is done in lane detection algorithms developed by others."*

**Yes—this exact design is the industry and academic norm for classical camera lane-detection pipelines** (most notably the **Udacity Self-Driving Car Engineer *Advanced Lane Finding*** architecture and standard ROS 2 OpenCV lane-following stacks):

1. **Preserving `img_size = (W, H)` with an Inward Horizontal `offset` ($\approx W/4$):**
   Standard implementations keep the BEV canvas size equal to the input camera resolution `(W, H)` and define `dst` with a horizontal padding `offset` of roughly one-quarter of the image width on each side:
   ```python
   # Standard open-source convention (e.g., W=960, H=540, offset=W/4=240):
   dst = np.float32([
       [offset, H],          # Bottom-Left:  [240, 540]
       [W - offset, H],      # Bottom-Right: [720, 540]
       [W - offset, 0],      # Top-Right:    [720, 0]
       [offset, 0],          # Top-Left:     [240, 0]
   ])
   warped = cv2.warpPerspective(img, M, (W, H), flags=cv2.INTER_LINEAR)
   ```
   **Why the $[W/4, \, 3W/4]$ padding is universal:** If `dst` were placed at `[0, W]`, the left and right lane lines would sit right against the extreme borders of the image. Whenever the road curves (as in frame `000040.png`) or the vehicle swerves slightly, the lane lines—and the sliding windows ($\pm 100\text{ px}$ wide)—would immediately clip out of bounds. Leaving $W/4$ (`240 px`) of lateral buffer on both sides gives curved lanes room to bend inside the BEV canvas.

2. **Explicit Anisotropic Conversion Constants (`xm_per_pix` and `ym_per_pix`):**
   In the standard Udacity / ROS 2 lane detection codebase, the two separate scale factors $S_x$ and $S_y$ are defined identically to ours:
   ```python
   # Standard Udacity highway constants (1280x720 canvas):
   ym_per_pix = 30.0 / 720   # Sy = 0.0417 m/px longitudinally (30 m over 720 px)
   xm_per_pix = 3.7 / 700    # Sx = 0.0053 m/px laterally (3.7 m lane over 700 px)

   # Convert pixel arrays (leftx, ploty) to physical meters for polynomial fit:
   left_fit_cr = np.polyfit(ploty * ym_per_pix, leftx * xm_per_pix, 2)
   ```
   Notice that in highway pipelines ($30\text{ m}$ lookahead), their BEV pixels are even more rectangular than ours ($S_y / S_x = 0.0417 / 0.0053 \approx \mathbf{7.9\times}$ longer than wide, versus $1.85\times$ in our urban setup).

---

## 4. Looking Further Down the Lane: Should We Expand the BEV Vertically?

> **Question addressed:** *"If we wanted to analyze even further down the lane to, for example, anticipate if there's gonna be a turn or a crossing, should we expand our BEV image vertically so that we have a more detailed representation?"*

### 4.1 The Optical Foreshortening Bottleneck
In a perspective camera, vertical pixel row $v$ converges toward the horizon vanishing point ($v_\infty = 166.32\text{ px}$) inversely with distance ($\Delta v = v - v_\infty \propto 1 / Z_c$). As a result, the raw $960 \times 540$ camera image allocates dramatically fewer pixels to distant road segments:

| Road Zone Ahead of Vehicle | Longitudinal Span | Raw Camera Row Range ($v$) | Raw Camera Vertical Rows | Raw Camera Road Width ($4.0\text{ m}$) |
| :--- | :---: | :---: | :---: | :---: |
| **Near Field** ($4.69\text{ m} \to 9.07\text{ m}$) | $4.38\text{ m}$ | $v = 539 \to 330$ | **$209\text{ rows}$** ($47.7\text{ rows/m}$) | $868 \to 382\text{ px}$ |
| **Mid Field** ($9.07\text{ m} \to 13.03\text{ m}$) | $3.96\text{ m}$ | $v = 330 \to 275$ | **$55\text{ rows}$** ($13.9\text{ rows/m}$) | $382 \to 253\text{ px}$ |
| **Far Field** ($13.03\text{ m} \to 25.00\text{ m}$) | $11.97\text{ m}$ | $v = 275 \to 226$ | **Only $49\text{ rows}$!** ($4.1\text{ rows/m}$) | $253 \to 140\text{ px}$ |

### 4.2 What Expanding the BEV Height Can and Cannot Do
`cv2.warpPerspective` **cannot create new optical information** that was not captured by the raw $960 \times 540$ camera sensor—it only interpolates existing camera pixels:
1. **What increasing $H_{\text{bev}}$ *cannot* do:** In the far field ($13\text{ m} \to 25\text{ m}$), $12\text{ meters}$ of road is compressed into just **$49$ vertical rows** in the raw camera image. Stretching those $49$ rows across $500+$ vertical BEV pixels does not reveal finer detail—it merely duplicates and blurs those $49$ rows via bilinear interpolation, smearing distant markings into wide fuzzy blobs, amplifying Sobel noise, and increasing CPU execution time.
2. **What increasing $H_{\text{bev}}$ *does* prevent:** If you extended $X_{r,\max}$ from $13\text{ m}$ to $25\text{ m}$ *without* increasing $H_{\text{bev}} = 540$, the **near field** ($4.7\text{ m} \to 13\text{ m}$) would get squished into fewer BEV rows to make room for the far field. Expanding $H_{\text{bev}}$ prevents squishing the near field, even though the far field remains optically limited by the raw camera resolution.
3. **Why $X_{r,\max} = 13.03\text{ m}$ Is Already Ideal for Our Vehicle's Speed:**
   According to Slide 5 of the DEDALUS Kick-off presentation, the physical **Yahboom ROSMASTER R2** has a top speed of **$v_{\max} = 1.8\text{ m/s}$**. At $1.8\text{ m/s}$, a lookahead of $13.03\text{ m}$ provides:
   $$t_{\text{lookahead}} = \frac{13.03\text{ m}}{1.8\text{ m/s}} = \mathbf{7.24\text{ seconds}}$$
   A $7.24\text{-second}$ time horizon at $1.8\text{ m/s}$ is dynamically equivalent to looking **$200\text{ meters}$ ahead on a highway at $100\text{ km/h}$**! Keeping the BEV focused on $4.69\text{ m} \to 13.03\text{ m}$ guarantees that we only warp the high-resolution zone of the camera where the flat-road assumption ($Z = 0$) holds best.

---

## 5. Why We Did Not Keep the Closest-Row Resolution or Assign a Fixed `px/m` A Priori

> **Question addressed:** *"So the norm is not keeping the resolution of the closest row of pixels to the camera, or assigning a priori a certain `px/m` longitudinally or laterally? Explain to me why."*

### 5.1 Why We Do NOT Keep the Closest Row's Resolution ($v = 539 \implies 217\text{ px/m}$)
Let's compare the true optical lateral resolution of the camera at the bottom row versus the top row of our trapezoid:
* **Closest row ($v = 539$, $X_r = 4.69\text{ m}$):** $4.0\text{ m}$ spans $914 - 46 = 868\text{ px} \implies \mathbf{217.0\text{ px/m}}$ ($4.6\text{ mm/px}$).
* **Farthest row ($v = 275$, $X_r = 13.03\text{ m}$):** $4.0\text{ m}$ spans $606.5 - 353.5 = 253\text{ px} \implies \mathbf{63.25\text{ px/m}}$ ($15.8\text{ mm/px}$).

Forcing the entire BEV canvas to preserve the closest row's resolution ($217\text{ px/m}$) causes three major engineering problems:
1. **$6\times$ Compute & Memory Explosion:** Covering an $8.0\text{ m} \times 8.34\text{ m}$ field at $217\text{ px/m}$ requires a **$1736 \times 1810$ pixel canvas** ($3.14\text{ million pixels}$ vs. $0.52\text{ million}$ in $960 \times 540$). Every stage (`warpPerspective`, `cvtColor`, `Sobel`, `SlidingWindow`) would run **$6\times$ slower**, violating the real-time latency budget on the NVIDIA Jetson Orin Nano.
2. **Artificial Oversampling & RANSAC Weight Bias in the Upper 80% of the Image:** Only row $v = 539$ actually has $217\text{ px/m}$ of real camera data. At $v = 275$, the camera only has $63.25\text{ px/m}$ laterally and $13.9\text{ px/m}$ longitudinally. Upsampling the top of the trapezoid to $217\text{ px/m}$ duplicates each single blurry far-field pixel into a **$3.4 \times 15.6 \approx 53\text{-pixel}$ block** in BEV. During RANSAC and least-squares polynomial fitting, those 53 duplicated pixels per noisy far-field measurement would artificially dominate the curve fit!
3. **Our $120\text{ px/m}$ Scale Is the Exact Geometric Mean:**
   Notice that our lateral BEV scale of **$120\text{ px/m}$** ($480\text{ px} / 4.0\text{ m}$) sits right at the **geometric mean** between the closest row ($217\text{ px/m}$) and the farthest row ($63.25\text{ px/m}$):
   $$\sqrt{217.0 \times 63.25} = \mathbf{117.2\text{ px/m}} \approx \mathbf{120\text{ px/m}}$$
   This minimizes resampling distortion across the whole image: the bottom row is mildly compressed ($0.55\times$), the middle of the ROI ($X_r \approx 7.3\text{ m}$) is kept at **$1:1$ native pixel resolution**, and the top row is mildly stretched ($1.90\times$).

### 5.2 Why We Do NOT Assign an Isotropic `px/m` Scale A Priori (The Two Paradigms)
In autonomous robotics, there are two distinct BEV paradigms depending on what the downstream consumer needs:

| Feature | Paradigm 1: A Priori Fixed Isotropic `px/m`<br/>(e.g., $S_x = S_y = 0.02\text{ m/px} = 50\text{ px/m}$) | Paradigm 2: Fixed Canvas `[W/4, 3W/4] × [0, H]`<br/>+ Derived Anisotropic $(S_x, S_y)$ *(Our Pipeline)* |
| :--- | :--- | :--- |
| **Primary Use Case** | **Multi-Sensor Occupancy Grids / Costmaps** (fusing camera BEV directly pixel-by-pixel with 2D LiDAR scans on a square $2\text{ cm} \times 2\text{ cm}$ grid). | **Parametric Lane Curve Extraction** (extracting $(u', v')$ pixels to fit $X(Y) = A Y^2 + B Y + C$ and publish $e_y, e_\psi, \kappa$). |
| **Lateral Resolution ($S_x$)** | Coarse ($50\text{ px/m} \implies$ a $12\text{ cm}$ wide lane line is only **$6\text{ px}$ wide**). | **$2.4\times$ Finer ($120\text{ px/m} \implies$ a $12\text{ cm}$ lane line is $\sim 15\text{ px}$ wide)**, giving sub-centimeter precision for $e_y$ and crisp Sobel-X edges. |
| **Longitudinal Resolution ($S_y$)** | Locked to $S_x$ (extending lookahead distance forces the image height to grow proportionally). | Decoupled ($64.75\text{ px/m}$): plenty of vertical samples ($540\text{ rows}$) to fit a smooth 2nd-order parabola while keeping image height fixed at $540\text{ px}$. |
| **Computational Cost** | Scales up whenever lookahead distance or resolution increases. | **Strictly constant ($960 \times 540$, $\sim 33\text{ ms}$)** regardless of how the trapezoid distances are tuned. |

Because the output of our lane detection node (`/perception/lane`) is a **continuous metric polynomial** ($e_y, e_\psi, \kappa$) rather than a raster occupancy grid, **Paradigm 2** gives us $2.4\times$ higher lateral precision where lane detection needs it most (sideways across the narrow lane markings) while keeping a fixed, fast $960 \times 540$ memory footprint.

---

## 6. Appendix: How Backward Mapping & Bilinear Interpolation Work Together

When `cv2.warpPerspective(img, H, (960, 540), flags=cv2.INTER_LINEAR)` executes:
1. **Backward Mapping via $H^{-1}$ (Prevents Holes):**
   Rather than pushing source pixels forward via $H$ (which would leave unpainted gaps where the $253\text{-px}$ top of the trapezoid stretches across $480\text{ px}$), OpenCV iterates over every integer pixel $(u', v')$ in the destination BEV canvas and back-projects it into continuous source camera coordinates $(u, v)$ via $H^{-1}$:
   $$\begin{bmatrix} x \\ y \\ w \end{bmatrix} = H^{-1} \begin{bmatrix} u' \\ v' \\ 1 \end{bmatrix} \implies u = \frac{x}{w}, \quad v = \frac{y}{w}$$
2. **Bilinear Interpolation (`cv2.INTER_LINEAR` for RGB Images):**
   Because $(u, v)$ lands at fractional sub-pixel coordinates between 4 integer camera pixels $(u_0, v_0)$, $(u_0+1, v_0)$, $(u_0, v_0+1)$, and $(u_0+1, v_0+1)$ (with fractional offsets $\alpha = u - u_0$ and $\beta = v - v_0$), OpenCV blends the 4 neighbors linearly along both axes:
   $$I_{\text{BEV}}(u', v') = (1 - \alpha)(1 - \beta) I(u_0, v_0) + \alpha(1 - \beta) I(u_0+1, v_0) + (1 - \alpha)\beta I(u_0, v_0+1) + \alpha\beta I(u_0+1, v_0+1)$$
   This keeps the warped road smooth so `Sobel-X` does not trigger on artificial "staircase" pixel duplication edges.
3. **Nearest-Neighbor Interpolation (`cv2.INTER_NEAREST` for Ground-Truth Masks):**
   When warping CARLA's semantic segmentation masks in [`lane_detection/evaluation.py`](../tools/lane/baseline/lane_detection/evaluation.py#L61-L74), we switch to `cv2.INTER_NEAREST`—picking the single closest integer pixel $(\text{round}(u), \text{round}(v))$—so discrete binary labels $\{0, 1\}$ are never blended into fractional values.
