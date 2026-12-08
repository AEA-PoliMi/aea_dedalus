# Alternative BEV Binary Mask Post-Processing Methods for Lane Instance Separation

This document surveys classical and geometric post-processing strategies used in autonomous driving perception stacks (ADAS, IEEE IV/ITSC literature, Caltech Lanes, and modular Baidu Apollo / Autoware pipelines) to convert an unlabeled **Bird's-Eye View (BEV) binary lane mask** into separated lane instances and smooth geometric curves—*independently of* the baseline Histogram + Sliding Window approach in the DEDALUS Technical Report.

---

## 1. Problem Formulation

After Inverse Perspective Mapping ([`lane_detection/perspective.py`](../tools/lane/baseline/lane_detection/perspective.py)) and color/gradient thresholding ([`lane_detection/color_filter.py`](../tools/lane/baseline/lane_detection/color_filter.py)), the perception pipeline holds a single 2D binary image $M(v, u) \in \{0, 1\}$ ($960 \times 540$, lateral scale $S_x = 0.00833\text{ m/px}$, longitudinal scale $S_y = 0.01911\text{ m/px}$).

A single-model curve fitter (OLS or standard RANSAC) cannot consume $M$ directly because:
1. **Instance ambiguity:** Pixels from the left boundary, right boundary, and any adjacent lanes are merged into one foreground class.
2. **Spatial & structural clutter:** Non-lane white/yellow structures remain in the mask—e.g., mid-lane road debris (`000020.png`, `000040.png`), off-road sidewalk grates (`000015.png`), manhole covers, and transverse box-junction grids (`000000.png`–`000008.png`).
3. **Intermittency & topology changes:** Dashed center lines leave large vertical gaps (`000010.png`, `000025.png`), sharp curves exit the lateral image boundary (`000040.png`), and intersections cause one side to disappear completely (`000045.png`–`000049.png`).

```mermaid
flowchart LR
    M["Unlabeled Binary BEV Mask<br/>M(v, u) ∈ {0, 1}"] --> P["Post-Processing /<br/>Instance Separation"]
    P --> L["Lane Instance 1<br/>{(u_i, v_i)}"]
    P --> R["Lane Instance 2<br/>{(u_j, v_j)}"]
    P --> N["Rejected Clutter /<br/>Noise Pixels"]
    L --> F["Curve Fitting &<br/>Metric Kinematics<br/>(κ, e_ψ, e_y)"]
    R --> F
```

---

## 2. Reference Baseline: Column Histogram + Sliding Windows

For comparison, the standard classical baseline works in two local steps:
1. Project a bottom vertical strip of $M$ onto the $u$-axis (column histogram) to pick one left peak and one right peak (`left_base_x`, `right_base_x`).
2. Stack $N$ rectangular windows from bottom to top, recentering each box on the mean $u$ of pixels inside it whenever the pixel count exceeds `minpix`.

| Strengths | Known Weaknesses |
| :--- | :--- |
| Simple, intuitive, very fast (`< 2 ms`) | Assumes a fixed two-boundary (left/right) ego-lane layout; struggles during lane changes |
| Easily handles moderate curves via recentering | Bottom-half histogram misses dashes located only in the upper BEV half |
| Cleanly separates clustering from RANSAC fitting | Greedy local boxes can be pulled sideways by adjacent clutter or box-junction bars |

---

## 3. Six Alternative Post-Processing Paradigms

### Method 1: Row-Wise Scanline Run-Length Peak Extraction + Bottom-Up Tracking

Instead of aggregating columns into a global histogram and marching wide fixed boxes, this approach processes the BEV image horizontally slice-by-slice.

* **Mechanism:**
  1. Sample horizontal scanlines every $\Delta v$ rows (e.g., $\Delta v = 10\text{–}15\text{ px}$ from bottom to top).
  2. On each scanline, extract contiguous foreground **runs** $(u_{\text{start}}, u_{\text{end}}, w = u_{\text{end}} - u_{\text{start}})$.
  3. **Physical stripe-width filter:** Immediately reject runs that are too narrow ($w < w_{\min}$, speckle) or too wide ($w > w_{\max}$, e.g., $> 35\text{ px} \approx 0.29\text{ m}$ at $120\text{ px/m}$—eliminating manhole covers, crosswalks, and wide trash blobs before clustering even begins).
  4. Compress each surviving run to its centerline midpoint $(u_{\text{mid}}, v)$.
  5. **Track association:** Link midpoints upward from row $k$ to row $k+1$ into separate lane polylines via nearest-neighbor / Hungarian assignment or a lightweight 1D lateral predictor $\hat{u}_{k+1} = u_k + \dot{u}_k \Delta v$, maintaining a coast counter to bridge dashed-line gaps.

* **Pros:**
  * Compresses $10^4+$ binary mask pixels into $\sim 30\text{–}80$ clean centerline coordinates, accelerating downstream RANSAC/OLS by an order of magnitude.
  * Rejects wide non-lane blobs *by construction* using known BEV metric stripe width.
  * Detects an **arbitrary number of lanes** ($0, 1, 2, 4+$) and requires no bottom-half anchor.
* **Cons:**
  * A transverse marking (e.g., stop bar or yellow box-junction crossbeam) intersecting a lane widens that scanline's run beyond $w_{\max}$, causing that single row to drop out (handled by coasting over the missing row).

---

### Method 2: Connected Component Analysis (CCA) + Shape Filtering + Tangent Graph Linking

Widely used in classical ADAS stacks and earlier modular perception pipelines (e.g., legacy Baidu Apollo and Autoware segmentation post-processors).

* **Mechanism:**
  1. Run 8-connected component labeling (`cv2.connectedComponentsWithStats`) on $M$ so every continuous solid line or individual dash becomes a discrete blob $C_i$.
  2. **Geometric shape filtering:** For each blob, compute area, bounding box, lateral thickness, and principal axis orientation $\theta_i$ (via PCA on pixel coordinates or `cv2.fitLine`). Discard small speckles, nearly circular blobs (trash bags, manholes), and near-horizontal bars ($|\theta_i| > \theta_{\max}$, such as crosswalks and transverse box-junction lines).
  3. **Dash-to-lane graph linking:** Model surviving blobs as graph nodes. Add a directed edge $C_i \to C_j$ if the bottom endpoint of $C_j$ lies along the projected tangent of $C_i$'s top endpoint within a plausible longitudinal dash gap and small lateral error. Extract maximal chains (or Minimum Spanning Tree components) as complete lane instances.

* **Pros:**
  * Very fast (`~1–2 ms` in OpenCV C++).
  * Naturally invariant to lateral ego-vehicle position (robust during lane changes).
  * Filters out non-lane geometries *before* pixel grouping.
* **Cons:**
  * **Touching-blob vulnerability:** If a shadow, glare streak, or transverse box-junction bar touches a lane line by even a single pixel, CCA merges both structures into one composite component. Mitigating this requires morphological skeletonization and junction/branch splitting.

---

### Method 3: Anisotropic (Directional) DBSCAN

Density-based clustering adapted specifically to the elongated geometry of painted lanes in Bird's-Eye View.

* **Mechanism:**
  1. Thin or downsample active BEV pixels (e.g., $4\times$ stride or row-wise centroids) to keep point count $N \lesssim 1000$ for real-time performance.
  2. Apply an **anisotropic coordinate scaling** (equivalently, an elliptical Mahalanobis distance metric) that compresses longitudinal distance relative to lateral distance:
     $$d_{\text{aniso}}\!\left((u_1, v_1), (u_2, v_2)\right) = \sqrt{(u_1 - u_2)^2 + \alpha^2 (v_1 - v_2)^2}, \qquad \alpha \in [0.15, 0.30]$$
  3. Run DBSCAN with radius $\varepsilon$ and minimum neighbors `MinPts`.

* **Pros:**
  * Requires **no predefined number of lanes** and no bottom anchor.
  * Automatically labels isolated debris, noise dots, and off-road speckles as outliers (`label = -1`).
  * Longitudinal compression ($\alpha < 1$) allows a single neighborhood to jump vertically across dashed-line gaps without laterally merging parallel left and right lanes.
* **Cons:**
  * $O(N \log N)$ complexity makes raw-pixel DBSCAN too slow on full-resolution masks without prior subsampling/thinning.
  * Fixed vertical anisotropy weakens on very sharp turns ($\gtrsim 45^\circ$), where the lane tangent rotates toward the horizontal axis.

---

### Method 4: Multi-Model / Sequential RANSAC and Coupled Parallel-Lane RANSAC

These methods skip a separate spatial clustering stage (or elevate RANSAC to solve clustering and fitting jointly).

#### 4A. Sequential RANSAC (and Multi-Model Preference Clustering / J-Linkage)
* **Mechanism:** Run standard RANSAC directly on the entire BEV foreground point set $\mathcal{P}$ to find the highest-consensus parabola $u = a v^2 + b v + c$ (constrained by physically plausible slope and curvature limits). Remove its inliers from $\mathcal{P}$, and repeat until the remaining consensus falls below a threshold.
* **Pros:** Zero box/window heuristics; directly extracts arbitrary numbers of lanes.
* **Cons:** Greedy—in cluttered scenes (e.g., yellow cross-hatched box junctions), the first hypothesis can fit a false diagonal across multiple markings and corrupt subsequent iterations. Multi-model preference methods (e.g., J-Linkage / T-Linkage) reduce greediness at higher CPU cost.

#### 4B. Coupled (Simultaneous) Parallel-Lane RANSAC
* **Mechanism:** Exploits the strongest geometric prior in BEV: left and right ego-lane markings are approximately parallel curves sharing curvature $a$ and heading slope $b$, offset laterally by physical lane width $W_{\text{lane}}$:
  $$u_L(v) = a v^2 + b v + c_L, \qquad u_R(v) = a v^2 + b v + (c_L + W_{\text{lane}})$$
  During RANSAC, hypotheses over $(a, b, c_L, W_{\text{lane}})$—with $W_{\text{lane}}$ bounded to realistic road widths (e.g., $2.8\text{–}4.5\text{ m}$)—are scored by the **joint inlier consensus across both sides simultaneously**.
* **Pros:**
  * A clear solid line on one side geometrically constrains and stabilizes a dashed, faded, or partially occluded line on the opposite side.
  * Physically prevents impossible converging, crossing, or wildly diverging left/right fits.
  * Can also be used *downstream* of Sliding Windows, Scanline Tracking, or CCA as a stronger replacement for independent left/right RANSAC.
* **Cons:** Assumes roughly constant lane width (needs slight relaxation at highway splits/merges or widening intersections).

---

### Method 5: Restricted-Angle Hough / Radon Transform $\rightarrow$ Corridor + RANSAC Splines

Classic urban lane-detection architecture exemplified by **Mohamed Aly (2008), *"Real-time Detection of Lane Markers in Urban Streets"*** (Caltech Lanes, 50 Hz on a single 2008 CPU core).

* **Mechanism:**
  1. Run a simplified Hough or Radon transform on the BEV binary mask restricted to plausible near-vertical lane angles (e.g., $\theta \in [-35^\circ, +35^\circ]$).
  2. Extract local maxima in $(\rho, \theta)$ space to obtain global straight-line seeds for *all* visible lanes simultaneously.
  3. Define a narrow spatial corridor around each seed line and fit a **RANSAC quadratic polynomial or Bezier spline** to capture curvature while rejecting outliers.
  4. Apply geometric plausibility filtering (length, spacing, smoothness) before projecting back to perspective space.

* **Pros:**
  * Globally accumulates evidence across the full BEV height, so sparse dashed lines reinforce each other cleanly even when the near-field bottom half is empty.
  * Fast, deterministic, and naturally multi-lane.
* **Cons:**
  * Standard straight-line Hough peaks blur on tight curves unless the BEV is split into near/far horizontal bands or replaced with a slower Curved/Generalized Hough Transform.

---

### Method 6: Dynamic Programming (DP) Path Optimization + Temporal Kalman / Particle Tracking

Formulates lane extraction as global sequential optimization within a frame and recursive Bayesian state estimation across frames.

* **Mechanism:**
  * **Single-frame DP (Viterbi-style shortest path):** Treat the BEV mask (or its Euclidean distance transform) as a directed layered graph from bottom row $v = H-1$ to top row $v = 0$. Minimize a cumulative cost combining data fidelity (rewarding active lane pixels) and smoothness penalties on lateral step $|\Delta u|$ and curvature change $|\Delta^2 u|$:
    $$J(u_0, \dots, u_{H-1}) = \sum_{v} \left[ c_{\text{data}}(u_v, v) + \lambda_1 (u_v - u_{v+1})^2 + \lambda_2 (u_{v-1} - 2u_v + u_{v+1})^2 \right]$$
  * **Temporal Kalman / Particle Filter:** Represent lane coefficients $(a, b, c_L, c_R)$ or clothoid kinematics $(e_y, e_\psi, \kappa, \dot{\kappa})$ as a dynamic state tracked across frames at 20 Hz. Use the predicted state at frame $t$ to gate valid measurements directly inside a tight predicted ribbon.

* **Pros:**
  * DP guarantees the **globally optimal** smooth curve rather than making greedy local box jumps.
  * Temporal filtering suppresses frame-to-frame jitter and bridges multi-frame occlusions (vehicles, intersections, shadows).
* **Cons:**
  * DP extracts one path per pass (requiring left/right partitioning or sequential masking) and requires tuning cost weights $(\lambda_1, \lambda_2)$.
  * Temporal filters still rely on a single-frame detector (any of Methods 1–5 or Sliding Windows) for initialization and recovery after lost tracks.

---

## 4. Side-by-Side Comparison Matrix

| Method | Needs Bottom Anchor? | Bridges Dashed Gaps | Sharp Curves (`000040`) | Arbitrary # Lanes / Lane Changes | Clutter & Debris Rejection | CPU Latency (Jetson / x86) | Implementation Complexity |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Baseline: Histogram + Sliding Windows** | Yes *(unless fallback)* | Good *(coasting)* | Good | Poor *(fixed L/R)* | Moderate | **Very Fast** (`< 2 ms`) | **Low** |
| **1. Scanline Run-Length + Tracking** | **No** | Good | **Very Good** | **Excellent** | **High** *(width filter)* | **Very Fast** (`~1–2 ms`) | Low–Moderate |
| **2. CCA + Shape + Tangent Graph** | **No** | Good | **Very Good** | **Excellent** | **High** *(shape/angle)* | **Very Fast** (`~1–2 ms`) | Moderate |
| **3. Anisotropic DBSCAN** | **No** | Good | Moderate | **Excellent** | **High** (`-1` noise) | Moderate *(needs thinning)* | Low *(with `scipy`/`sklearn`)* |
| **4A. Sequential RANSAC** | **No** | **Excellent** | **Very Good** | Good | Moderate–High | Moderate | Moderate |
| **4B. Coupled Parallel-Lane RANSAC** | **No** *(or seeded)* | **Excellent** | **Very Good** | Ego-lane pair | **Very High** | Moderate (`~2–5 ms`) | Moderate |
| **5. Restricted Hough $\rightarrow$ Spline** | **No** | **Excellent** | Moderate | **Excellent** | High | Fast (`~2–4 ms`) | Moderate |
| **6. Dynamic Programming (+ Kalman)** | **No** | Good | **Excellent** | Multi-pass | High | Moderate | Moderate–High |

---

## 5. Recommended Strategy for DEDALUS

1. **Phase 1 (Current Baseline):** Implement **Column Histogram + Sliding Windows** cleanly and modularly (`lane_detection/sliding_window.py`) to match the DEDALUS Technical Report specification and establish an interpretable quantitative benchmark on the 50 CARLA Town10HD frames.
2. **Phase 2 (Highest-Value Classical Upgrades to Ablate Later):**
   * **Clustering upgrade:** Benchmark **Method 1 (Scanline Run-Length Midpoints + Track Linking)** against Sliding Windows—it directly exploits our known BEV lateral scale (`120 px/m`, stripe width `~15 px`) to eliminate wide debris/manholes, drops bottom-anchor fragility, and runs in `< 2 ms`.
   * **Fitting upgrade:** Pair the clustered points with **Method 4B (Coupled Parallel-Lane RANSAC)** so a strong solid right boundary stabilizes a sparse dashed left boundary (and vice versa during intersections like `000045`–`000049`).
   * **Temporal upgrade (ROS 2 20 Hz node):** Add a lightweight **Kalman filter** (or polynomial-ribbon warm start) over the fitted metric lane parameters $(e_y, e_\psi, \kappa)$ to smooth controller inputs on the Yahboom ROSMASTER R2.
