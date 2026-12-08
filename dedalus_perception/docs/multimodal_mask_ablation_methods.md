# Multimodal Lane Mask Ablation Methods & Selection Rationale

> **DEDALUS Perception Stack** (Politecnico di Milano — CARLA `Town10HD` $\rightarrow$ Yahboom ROSMASTER R2)  
> **Scope:** Complete technical specification of all candidate methods evaluated in [`ablation_sobel.py`](../tools/lane/baseline/scripts/ablation_sobel.py), [`ablation_white.py`](../tools/lane/baseline/scripts/ablation_white.py) / [`ablation_white_v2.py`](../tools/lane/baseline/scripts/ablation_white_v2.py), and [`ablation_yellow.py`](../tools/lane/baseline/scripts/ablation_yellow.py), together with the empirical and mathematical reasons certain Round 1 White Mask methods were discarded or redesigned.

---

## 1. Architecture & Controlled Ablation Protocol

The classical segmentation stage (`ColorLaneFilter`) takes a rectified Bird's-Eye View (BEV) road image ($960 \times 540$ BGR, $120.0\text{ px/m}$ lateral, $\sim 52\text{–}54\text{ px/m}$ longitudinal) and fuses three complementary binary masks (`uint8` $\in \{0, 1\}$) via bitwise OR:

```mermaid
flowchart LR
    BEV["BEV Road Image<br/>(960x540 BGR)"] --> W["White Mask Branch<br/>(HLS L-Channel)<br/>T0 -> T7"]
    BEV --> Y["Yellow Mask Branch<br/>(LAB / HSV / RGB Ratio)<br/>Y0 -> Y7"]
    BEV --> S["Gradient Branch<br/>(Sobel-X Edges)<br/>S0 -> S5"]
    W --> OR["Bitwise OR Fusion<br/>(W | Y | S)"]
    Y --> OR
    S --> OR
    OR --> OUT["Combined Binary Mask<br/>-> Sliding Window -> RANSAC"]
```

### Experimental Controls
1. **Single-Branch Isolation:** Each ablation script varies **only one branch** while holding `PerspectiveTransformer` and the other two branches fixed at the current `v9` baseline (`L >= 170`, `B >= 140`, `CV_32F` Sobel-X + SIMD `1×3` NMS).
2. **Ground-Truth Preservation:** CARLA semantic segmentation masks (`RoadLine` class tag `24`) are warped into BEV strictly with nearest-neighbor interpolation (`cv2.INTER_NEAREST`) to avoid label corruption.
3. **Dual Evaluation Metrics:** Every variant is measured on:
   * **Standalone Branch Quality** (e.g., $\pm 1\text{ px}$ boundary Precision/Recall/F1 for Sobel; standalone Precision/Recall/FP for White and Yellow).
   * **End-to-End Combined Mask Quality** (`W | Y | S` Macro IoU, Micro IoU, Precision, Recall, F1) and **in-memory per-frame latency** (ms, excluding warmup frame 0) against our `50 ms` (20 Hz) ROS 2 budget.
4. **Shared BEV Out-of-Bounds Border Guard:** Inverse Perspective Mapping fills pixels outside the camera FOV with black `(0, 0, 0)`, creating two sharp diagonal black triangles at the bottom corners of the BEV image.
   * **For Sobel-X:** The valid interior mask `(gray > 0)` is eroded by a `7×7` kernel (`sobel_blur_kernel + sobel_kernel + 1`) so the artificial black-to-asphalt step never generates diagonal false edges.
   * **For Local White & Yellow Filters:** Out-of-bounds pixels are pre-filled with the fast `8×8` subsampled median of the valid road surface before applying spatial filters (`Adaptive`, `Box-DoG`, `Top-Hat`, `CLAHE`), preventing 25–30 px fake white bands along the diagonal borders.

---

## 2. Sobel-X Gradient Mask Ablation (`S0 → S5`)

**Script:** [`scripts/ablation_sobel.py`](../tools/lane/baseline/scripts/ablation_sobel.py)  
**Physical Purpose:** Detect high-contrast longitudinal road boundaries via the horizontal spatial derivative $\left|\partial I / \partial x\right|$, rescuing worn or desaturated lane markings regardless of hue.

> [!NOTE]
> An earlier pre-ablation experiment (`v5`) tested a `5×5` Gaussian pre-blur before Sobel-X and was rejected because it introduced a 2-pixel outer edge halo around every lane line (dropping Micro IoU from `0.7144` to `0.7037`). All Sobel stages below therefore standardize on a crisp **`3×3` Gaussian pre-blur** (`sobel_blur_kernel=3`) followed by a `3×3` `CV_32F` Sobel-X operator.

### Candidate Methods

| Stage | Method & Core Formulation | Target Problem / Motivation | Key Trade-Offs |
| :--- | :--- | :--- | :--- |
| **`S0_Linear_Raw`** | `Blur(3×3)` $\rightarrow$ `Sobel-X (CV_32F)` $\rightarrow$ normalize by $\max(\max|\nabla_x I|, 180)$ $\rightarrow$ threshold $\ge 80$. *(Former `v6` baseline, no NMS.)* | Fast linear edge baseline with a `180.0` normalization floor so empty asphalt frames do not amplify low-level grain noise to `255`. | Leaves thick 3–5 px blurred edge bands on both sides of every lane line, creating thousands of off-edge halo FPs. |
| **`S1_Linear_NMS`** *(Current `v9`)* | Same as `S0` **+ SIMD 1D Horizontal Non-Maximum Suppression**: retain pixel only if $|\nabla_x I(x,y)| = \text{dilate}_{1\times 3}(|\nabla_x I|)(x,y)$. | Thins thick Sobel bands to exact **1-pixel-wide** ridge peaks using a pre-allocated `1×3` OpenCV dilation kernel (`2.62×` faster than `float64` NumPy shifting in `v8`, with `0 px` output difference). | Still relies on *linear* intensity differences; in deep dark shadows ($I \to \alpha I$), $|\nabla_x(\alpha I)| = \alpha|\nabla_x I|$ shrinks proportionally with darkness. |
| **`S2_Log_Raw`** | Apply $\tilde{I} = \ln(I + 1)$ before `Sobel-X`, normalize with equivalent log floor `1.44` ($\approx 180 / 125$), threshold $\ge 80$ (no NMS). | **Multiplicative shadow invariance:** Under lighting scaling $I \to \alpha I$, $\partial_x \ln(\alpha I) = \partial_x \ln I$, keeping shadowed lane edges as strong as sunlit ones. | Amplifies relative contrast on dark asphalt cracks/pebbles (`ln` stretches low intensities); lacks NMS thinning. |
| **`S3_Log_NMS`** | `S2_Log_Raw` **+ SIMD `1×3` 1D Horizontal NMS**. | Exact apples-to-apples **shadow/sunset/night challenger** to `S1_Linear_NMS` (`v9`), isolating the pure effect of linear vs. logarithmic intensity domains with identical NMS thinning. | Slightly slower than `S1` (adds `np.log`) and slightly more sensitive to dark asphalt texture under bright `ClearNoon` sun. |
| **`S4_Log_MAD`** | Log-domain `Sobel-X` + per-frame robust noise-floor threshold: $T = \max\left(\text{med} + 6.0 \cdot 1.4826 \cdot \text{MAD},\; 0.35\right)$ (`4×4` subsampled). | Replaces global max-normalization (which can be skewed by a single specular reflection or bright car bumper) with a robust distribution estimate of background asphalt noise. | When asphalt is smooth, $\text{MAD}$ becomes very small and `k=6` floods near-field asphalt texture with FPs unless retuned per lighting regime. |
| **`S5_Log_MAD_Hyst`** | Log-domain `Sobel-X` + SIMD `1×3` NMS + **Canny-style Hysteresis** via 8-connected components ($k_{\text{high}} = 7.0$, $k_{\text{low}} = 4.0$, floors `0.45` / `0.25`). | Rejects isolated noise spikes above $T_{\text{low}}$ while keeping continuous weak edge segments connected to strong lane-edge seeds above $T_{\text{high}}$. | Highest computational cost (`connectedComponents` + dual threshold), sensitive to near-field asphalt ridges connecting to lane lines. |

---

## 3. White Lane Mask Ablation (`W0 → W7` & `T0 → T7`)

**Scripts:** [`scripts/ablation_white.py`](../tools/lane/baseline/scripts/ablation_white.py) (Round 1, archived in `v10_ablation_white`) $\rightarrow$ [`scripts/ablation_white_v2.py`](../tools/lane/baseline/scripts/ablation_white_v2.py) (Round 2, archived in `v11_ablation_white_tuned`)

**Physical Purpose:** Isolate achromatic white lane paint on the **HLS Lightness ($L$)** channel. Because luminance is coupled to scene illumination ($L \propto \text{albedo} \times \text{irradiance}$), sunlit gray asphalt ($L \approx 165$) can be brighter than worn or shadowed white paint ($L \approx 155$), breaking static global thresholds.

### 3.1 Active Round 2 Candidate Methods (`T0 → T7` in `ablation_white_v2.py`)

| Variant | Method & Exact Parameters | Physical Principle | Strengths & Failure Modes |
| :--- | :--- | :--- | :--- |
| **`T0_Baseline`** *(Current `v9`)* | Hardcoded global threshold: $L \ge 170$. | Assumes constant road exposure and paint brightness. | Fastest (`~3.3 ms`), zero spatial artifacts, but fails under shadows, dim overcast/sunset, or bright sunlit concrete patches. |
| **`T1_Global_Med30`** | Per-frame dynamic global threshold: $L \ge \min(\text{med}_{\text{road}}(L) + 30,\; 250)$ using `8×8` subsampled valid pixels. | Tracks **global** exposure/weather brightness shifts (bright noon vs. dim clouds/sunset) at nearly zero cost (`~3.4 ms`). | Still globally uniform across the frame: fails when **half the road is in shadow** or when bright concrete repair patches / manholes / curbs are $> \text{med} + 30$. |
| **`T2_CLAHE`** | Contrast Limited Adaptive Histogram Equalization (`clipLimit=2.0`, `tileGridSize=(8, 8)`) on FOV-filled $L$, then $L_{\text{eq}} \ge 175$. | Locally equalizes contrast within `8×8` image tiles to lift faint shadowed lanes while capping noise amplification. | Amplifies asphalt grain in empty road tiles where no lane line is present to anchor the upper histogram tail (noticeable red speckle on uniform roads). |
| **`T3_Adaptive_Mean`** | `cv2.adaptiveThreshold(ADAPTIVE_THRESH_MEAN_C, blockSize=61, C=-22)` on FOV-filled $L$: pixel active if $L(x,y) > \mu_{61\times 61}(x,y) + 22$. | Local uniform box-mean background subtraction via $O(1)$ SIMD box filter. Compares each pixel against its `0.51 m × 1.15 m` road neighborhood. | Fast (`~5.7 ms`), **100% 2D rotation-invariant**, suppresses wide concrete patches, manholes, and bright curbs; slightly lower recall on very wide stop bars/crosswalks (`> 61 px`). |
| **`T4_BoxDoG_61`** | Bandpass Box Difference: $\text{GaussianBlur}_{5\times 5}(L) - \text{BoxBlur}_{61\times 61}(L) \ge 22$. | Same local background invariance as `T3`, plus **`5×5` foreground pre-smoothing** to reject single-pixel specular sparkles/rain glints before thresholding. | Highest precision among isotropic filters; clean on both curves and horizontal markings; rejects concrete patches and manholes. |
| **`T5_BoxDoG_81`** | Wider Bandpass Box Difference: $\text{GaussianBlur}_{5\times 5}(L) - \text{BoxBlur}_{81\times 81}(L) \ge 25$. | Enlarges background window to `81×81` (`0.68 m` wide) so wider stripes suffer even less self-inclusion in the local mean. | Slightly higher recall on thick markings than `T4`, slightly less aggressive suppression of medium-sized glare blobs (`~50–70 px`). |
| **`T6_Smooth_TH1D`** | Pre-smoothed **1D Horizontal White Top-Hat**: $\tilde{L} = \text{Blur}_{5\times 5}(L)$, then $\tilde{L} - (\tilde{L} \circ B_{51\times 1}) \ge 28$. | Morphological opening with a `51×1` horizontal bar (`0.425 m` wide) erases bright structures narrower than `51 px` (lanes are `12–18 px`) while keeping wide bright surfaces (concrete slabs, manholes, glare, zebra crosswalks) intact in the background estimate—so subtracting the opening isolates **strictly narrow vertical/curved stripes**. | Best clutter rejection (erases manholes, trash, concrete patches, and crosswalks!); tracks curves up to $\sim 70^\circ$, **but** erases nearly-horizontal white dashes ($\sim 90^\circ$ intersection turns, e.g., `train_s01/000113`). |
| **`T7_Smooth_THDual`** | Pre-smoothed **Dual-1D White Top-Hat**: $\tilde{L} = \text{Blur}_{5\times 5}(L)$, then $\max\left(\text{TH}_{51\times 1}(\tilde{L}),\; \text{TH}_{1\times 51}(\tilde{L})\right) \ge 28$. | Takes the pixelwise maximum of horizontal and vertical 1D Top-Hats to stay responsive to **both** longitudinal lanes and horizontal/steeply-angled markings while still rejecting large 2D bright slabs (`> 51×51 px`). | Fixes `T6`'s $90^\circ$ horizontal-dash blind spot while preserving manhole/concrete-patch suppression; slightly lower precision than `T6` along horizontal pavement seams. |

---

### 3.2 Why Round 1 White Mask Methods Were Discarded or Redesigned (`v10` $\rightarrow$ `v11`)

In Round 1 ([`scripts/ablation_white.py`](../tools/lane/baseline/scripts/ablation_white.py), archived in `v10_ablation_white`), we evaluated 8 initial candidates (`W0`–`W7`) across 50 CARLA `ClearNoon` frames. Visual inspection and quantitative diagnostics revealed **four concrete mathematical failure modes** that directly drove what we permanently discarded versus what we redesigned for Round 2 (`T0`–`T7`):

| Round 1 Method (`v10`) | Round 1 White IoU / Comb MicIoU | Round 1 Latency | Decision | Round 2 Replacement (`v11`) & Gain |
| :--- | :---: | :---: | :--- | :--- |
| **`W4_TopHat_Circular`** *(2D `35×35` ellipse)* | **`0.1297`** / **`0.2218`** | **`32.04 ms`** | **Permanently Discarded** | Replaced by `T3`/`T4`/`T7` (`0.79–0.82` IoU, `5.8–8.4 ms`) |
| **`W1_Adaptive`** *(`GAUSSIAN_C`, `61`, `C=-25`)* | **`0.3742`** / `0.6324` | `20.01 ms` | **Discarded & Replaced** | Replaced by `T3_Adaptive_Mean` (`0.8152` White IoU, **`+44.1%`**, **`3.4×` faster**) |
| **`W7_DoG`** *(`Blur(5) - GaussBlur(61)`)* | **`0.3521`** / `0.6261` | `13.22 ms` | **Discarded & Replaced** | Replaced by `T4_BoxDoG_61` / `T5_BoxDoG_81` (`0.8016` White IoU, **`+45.0%`**, **`2.2×` faster**) |
| **`W2_TopHat_1D`** & **`W3_TopHat_Dual1D`** *(unsmoothed)* | `0.4885` / `0.3692` | `6.16–6.67 ms` | **Redesigned** *(added `5×5` blur)* | Upgraded to `T6_Smooth_TH1D` (`0.8246`, **`+33.6%`**) & `T7_Smooth_THDual` (`0.8169`, **`+44.8%`**) |
| **`W6_Global_Adaptive`** *(`med + 35`)* | `0.7558` / `0.7659` | `5.70 ms` | **Retuned** *(offset `35 → 30`)* | Tuned to `T1_Global_Med30` (`0.8165` White IoU, **`+6.1%`**) |

#### Root-Cause Breakdown of Each Discarded / Redesigned Method

1. **Why `W4_TopHat_Circular` (`MORPH_ELLIPSE 35×35`) Was Permanently Discarded**
   * **2D Morphological Minimum Explosion:** Morphological opening $I \circ B = (I \ominus B) \oplus B$ begins with a local **minimum** (erosion) over the structuring element $B$. A 2D `35×35` ellipse contains $\sim 960$ pixels. In real/CARLA near-field asphalt, **one single dark pebble or micro-crack** ($L \approx 85$) anywhere inside that 960-pixel disk drags the eroded background down to `85`. Every ordinary gray asphalt pixel ($L \approx 125$) inside that disk then produces a Top-Hat response $125 - 85 = 40 \ge 25$, flooding the road with false positives (**Precision collapsed to `0.2225`**!).
   * **Prohibitive $O(r^2)$ Latency (`32.04 ms`):** Unlike 1D rectangular kernels (`51×1`) or separable box blurs, a 2D elliptical structuring element cannot be separated into two 1D passes—consuming **64% of our entire `50 ms` (20 Hz) pipeline budget** on the white mask alone.
   * **Strict Dominance:** Every desirable property of `W4` (2D rotation invariance + wide-blob rejection) is achieved far more cleanly and `4–6×` faster by `T3_Adaptive_Mean`, `T4_BoxDoG_61`, and `T7_Smooth_THDual`.

2. **Why `W1_Adaptive` (`ADAPTIVE_THRESH_GAUSSIAN_C`, `61`) and `W7_DoG` (`GaussianBlur(61)`) Were Discarded & Replaced**
   * **Gaussian Self-Cancellation of the Lane Stripe:** When `sigma = 0` is used in OpenCV for a `61×61` Gaussian kernel, OpenCV applies the default formula:
     $$\sigma = 0.3 \cdot \left(\frac{61 - 1}{2} - 1\right) + 0.8 = \mathbf{9.5\text{ px}}$$
     A Gaussian with $\sigma = 9.5\text{ px}$ places $\sim 68\%$ of its weight within $\pm 9.5\text{ px}$ of the center pixel. Because our BEV lane markings are **`15–20 px` wide**, a pixel in the center of a white lane line ended up **averaging mostly with its own white lane pixels**! That inflated the estimated background $\mu_{\text{gauss}}$ right on top of the stripe, causing the center of every white lane line to cancel itself out (**Recall collapsed to `~73%`**, White-Only IoU `0.35–0.37`).
   * **Unnecessary Compute Overhead (`13–20 ms`):** Large `61×61` Gaussian convolutions require floating-point weighted passes, whereas a uniform box average (`ADAPTIVE_THRESH_MEAN_C` / `cv2.blur`) runs in **$O(1)$ per pixel** regardless of kernel size (`5.88 ms`, **`3.4×` faster**) AND spreads weight uniformly across all $61 \times 61 = 3{,}721$ pixels so the `15 px` stripe contributes $< 25\%$ to the local background estimate.

3. **Why Unsmoothed `W2_TopHat_1D` and `W3_TopHat_Dual1D` Were Redesigned**
   * Although much faster (`~6.2 ms`) and cleaner than the 2D circular disk, raw 1D erosion across `51` pixels still hit isolated dark asphalt pebbles (`L ~ 85`) in the high-resolution near-field (`v > 350`), producing scattered red false positives across the bottom of the BEV (`Precision = 0.6205` for `W2`, `0.5068` for `W3`).
   * Inserting a lightweight **`5×5` Gaussian pre-smoothing** (`T6_Smooth_TH1D`, `T7_Smooth_THDual`) averaged away 1–2 px dark pebbles before morphological erosion while keeping `15 px` lane markings sharp—boosting White-Only IoU by **`+33.6%` to `+44.8%`**!

4. **Why `W6_Global_Adaptive` (`med + 35`) Was Retuned to `T1_Global_Med30` (`med + 30`)**
   * On bright sunlit frames with worn/faded paint (e.g., `000040.png`), `road_med + 35` overshot the faint lane intensity and dropped pieces of the lane line. Lowering the margin to `+30` improved White-Only IoU from `0.7558` to `0.8165`.

> [!IMPORTANT]
> **Evaluation Insight from `train_s01` (`v14`):** CARLA's semantic tag `24` (`RoadLine`) labels not only lane boundaries, but also **massive zebra crosswalks, stop bars, "STOP" stencils, and giant turn arrows** (`60k–114k` GT pixels/frame on 43 of 200 frames). Width-selective local filters (`T6`, `T3`, `T4`) intentionally suppress wide bright slabs—which **improves** real lane keeping (eliminating catastrophic false positives on bright concrete road-repair patches in `000051–000056`, manholes in `000085`, and bright curbs in `000199`), yet gets penalized by raw `tag == 24` pixel IoU on crosswalk frames. Final filter selection must therefore combine **pixel IoU on lane frames**, **visual clutter inspection**, and **downstream $e_y / e_\psi$ accuracy against `info.csv`**.

---

## 4. Yellow Lane Mask Ablation (`Y0 → Y7`)

**Script:** [`scripts/ablation_yellow.py`](../tools/lane/baseline/scripts/ablation_yellow.py) (archived ClearNoon baseline in `v13_ablation_yellow_clearnoon` & `train_s01` in `dataset_outputs/train_s01`)

**Physical Purpose & Why Yellow Differs From White:** Unlike white luminance ($L$), yellow is a **chrominance** signal (blue–yellow opponent contrast). Neutral asphalt, white glare, concrete slabs, and clouds all cluster near `LAB B ≈ 128–134`. Consequently, two white-mask methods were **excluded from the yellow ablation upfront**:
* **`1D Horizontal Top-Hat`:** Would erase horizontal yellow cross-hatched box-junction bars and hollow out wide double-yellow centerlines.
* **`CLAHE` / unfloored `Adaptive Threshold`:** Amplifies tiny warm-tinted noise (`B = 134` vs. `131`) on yellow-free urban roads, flooding gray asphalt with false positives whenever no yellow markings exist.

Instead, `Y0 → Y7` directly target yellow's **real failure modes**: (1) warm sunset / sodium-lamp / camera AWB casts shifting the entire road yellow, (2) deep shadows shrinking absolute `LAB B - 128` magnitude, (3) orange/red/brown distractors (bricks, cones, brake lights, autumn leaves), and (4) split sun/blue-shadow color temperatures.

### Candidate Methods

| Variant | Method & Exact Parameters | Target Failure Mode | Strengths & Trade-Offs |
| :--- | :--- | :--- | :--- |
| **`Y0_Baseline`** *(Current `v9`)* | Hardcoded global `LAB B >= 140`. | Baseline absolute blue–yellow chrominance cutoff. | Fast (`~3–6 ms`), strong recall on sunny `ClearNoon`, but blooms edge-halo FPs around yellow stripes and fails completely if sunset/AWB shifts asphalt `B` above `140`. |
| **`Y1_LAB_MedOff`** | Road-median white-balanced `LAB B`: $B \ge \min(\max(\text{med}_{\text{road}}(B) + 10,\; 136),\; 245)$. | **Global sunset / golden-hour / R2 AWB color cast.** | Acts as instant automatic road white-balance (tracks global warm shifts cleanly while the `136` floor prevents triggers if road shifts bluish); cuts ClearNoon yellow FP by **61–65%**. |
| **`Y2_LAB_AB_Gate`** | **2D `LAB (A, B)` Chromaticity Gate:** `Y1` condition on $B$ **AND** $A \in [\max(\text{med}_A - 25, 100),\; \min(\text{med}_A + 12, 146)]$. | **Orange/red/brown distractors** (taillights, orange cones, brick curbs, dirt) that have high $B$ *and* high red-channel $A$. | Keeps both lemon-yellow (`A ~ 122`) and golden-amber highway yellow (`A ~ 135–140`) while rejecting reddish-orange false positives (`A > 146`). |
| **`Y3_HSV_Yellow`** | **Shadow-Invariant HSV Gate:** $H \in [15, 38]$, $S \ge 55$, $V \ge 50$ (OpenCV 8-bit HSV). | **Deep shadows & dark faded yellow paint.** | Multiplicative darkening ($I \to \alpha I$) cancels out in Hue and Saturation; **fastest candidate** (`~2.7–5.5 ms`); vulnerable only to extreme global sunset hue shifts or very low-saturation faded paint. |
| **`Y4_NormYellow`** | **Photometric Normalized Yellowness Index (NYI):** $\text{NYI} = \frac{R + G - 2B}{R + G + B + \varepsilon} \ge 0.14$ **AND** $R > B + 12$ **AND** $G > B + 10$. | **Deep shadows & illumination gradients** without HSV hue-wrap discontinuities. | Illumination scale $\alpha$ cancels identically in numerator and denominator; crisp separation on ClearNoon (`road p95 = 0.08`, `yellow p05 = 0.15`); `float32` division increases CPU latency (`~17–26 ms`). |
| **`Y5_NYI_Adapt`** | **White-Balanced + Shadow-Invariant NYI:** $\text{NYI} \ge \max(\text{med}_{\text{road}}(\text{NYI}) + 0.07,\; 0.12)$ **AND** $R > B + 10, G > B + 8$. | **Simultaneous sunset color cast + deep shadows.** | Combines multiplicative brightness invariance (ratio) with additive chromatic cast compensation (road median offset); same `float32` compute cost as `Y4`. |
| **`Y6_LAB_BoxDoG`** | **Isotropic Local Box-DoG on `LAB B`:** $\text{Blur}_{5\times 5}(B) - \text{Box}_{61\times 61}(B) \ge 10$ **AND** $B \ge 136$. | **Spatially varying color temperature** (e.g., half the road in cool blue sky shadow, half in warm sunlight). | Rotation-invariant (keeps horizontal/diagonal yellow bars); `B >= 136` floor prevents neutral-road FPs; achieved **99.15–99.40% precision** (`-96%` FP!), with slightly reduced recall on dense/wide yellow grids. |
| **`Y7_LAB_DualTH`** | **Smoothed Dual-1D Top-Hat on `LAB B`:** $\max(\text{TH}_{51\times 1}(\tilde{B}),\; \text{TH}_{1\times 51}(\tilde{B})) \ge 12$ **AND** $B \ge 136$. | **Wide warm-tinted road patches / sunlit dirt** while preserving both vertical and horizontal yellow markings. | Width-selective across both axes (`-76–78%` FP vs. baseline) without erasing horizontal box-junction bars; moderate latency (`~13–16 ms`). |

---

## 5. Multi-Weather Selection Strategy

All **22 active ablation candidates** (`6 Sobel + 8 White + 8 Yellow`) are structured to run identically across the shared DEDALUS team recording split using automatic `camera_info.json` loading (`FOV = 90°`, `cam_x ≈ 2.971 m`, `cam_z = 1.5 m`, `pitch = -8.0°`):

1. **Dev / Tuning Set (`train_s01`–`train_s06` + `val_s01`):** `ClearNoon`, `CloudyNoon`, `ClearSunset`, `WetNoon`, `HardRainNoon`, `WetCloudySunset`.
   * Candidate winners will be selected using **Per-Condition IoU**, **Macro Average across conditions**, **Worst-Condition IoU** (to catch brittle failures at sunset or in heavy rain), **visual clutter audit**, and **steady-state latency** (`< 50 ms` total pipeline budget).
2. **Held-Out Test Set (`test_s01` & future `test_s02`):** Kept strictly untouched during tuning and evaluated **once** with the frozen winning configuration (both pixel metrics and downstream Sliding Window + RANSAC $e_y / e_\psi$ errors against `info.csv`) for an unbiased comparison against the team's U-Net baseline.
