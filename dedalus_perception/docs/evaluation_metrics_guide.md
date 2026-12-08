# Lane Detection Evaluation Metrics Guide

This document defines and compares every performance parameter evaluated in [`lane_detection/evaluation.py`](../tools/lane/baseline/lane_detection/evaluation.py) and [`scripts/evaluate_segmentation.py`](../tools/lane/baseline/scripts/evaluate_segmentation.py) for benchmarking the DEDALUS classical baseline against CARLA's ground truth—and later against U-Net semantic segmentation models.

---

## 1. Ground Truth & Confusion Matrix Primitives

In CARLA 0.9.16, the `sensor.camera.semantic_segmentation` sensor assigns every pixel an exact semantic class ID. Our evaluator extracts the binary ground-truth lane mask $G \in \{0, 1\}^{H \times W}$ for class tag **`24` (`RoadLine`)** and warps it into Bird's-Eye View (BEV) using **nearest-neighbor interpolation (`cv2.INTER_NEAREST`)** so discrete binary labels are never averaged across pixels.

Comparing our predicted binary BEV mask $P \in \{0, 1\}^{H \times W}$ against the ground-truth BEV mask $G$ pixel-by-pixel partitions all $H \times W$ pixels into four disjoint counts:

| Symbol | Name | Mathematical Definition | Visual Overlay Color | Meaning in Lane Detection |
| :---: | :--- | :---: | :---: | :--- |
| **$\text{TP}$** | **True Positives** | $\sum_{x,y} \mathbb{1}[P(x,y)=1 \land G(x,y)=1]$ | **Green** `(0, 255, 0)` | Real lane pixels correctly detected by the filter. |
| **$\text{FP}$** | **False Positives** | $\sum_{x,y} \mathbb{1}[P(x,y)=1 \land G(x,y)=0]$ | **Red** `(0, 0, 255)` | Background pixels (asphalt speckle, road debris, sidewalk grates, edge halos) wrongly labeled as lane. |
| **$\text{FN}$** | **False Negatives** | $\sum_{x,y} \mathbb{1}[P(x,y)=0 \land G(x,y)=1]$ | **Blue** `(255, 0, 0)` | True lane pixels missed by the filter (e.g., worn paint, dark shadows, far-field dimming). |
| **$\text{TN}$** | **True Negatives** | $\sum_{x,y} \mathbb{1}[P(x,y)=0 \land G(x,y)=0]$ | *(Unmarked / Dark)* | Background/asphalt pixels correctly rejected. |

> [!IMPORTANT]
> **Why standard Pixel Accuracy $\frac{\text{TP} + \text{TN}}{\text{TP} + \text{TN} + \text{FP} + \text{FN}}$ is NOT used:**
> In a Bird's-Eye View road frame, lane markings occupy only **1%–3%** of pixels, while background/asphalt ($\text{TN}$) makes up **97%–99%**. A broken detector that outputs an all-black image (`0` everywhere) would still achieve **98% pixel accuracy** while finding zero lanes! All four segmentation metrics below deliberately ignore $\text{TN}$.

---

## 2. Pixel-Level Segmentation Metrics

### 2.1 Precision (Positive Predictive Value)
Measures the **purity** of our predictions: out of all pixels our filter flagged as lane (`1`), what fraction are actually true lane markings?

$$\text{Precision} = \frac{\text{TP}}{\text{TP} + \text{FP}}$$

* **Range:** $[0, 1]$ (higher is better; `1.0` means zero false positives).
* **What lowers Precision:** Off-lane clutter (e.g., the sidewalk storm-drain grate in `000015.png`, white road trash in `000020.png` / `000040.png`), unsmoothed Sobel asphalt speckle, or blurred edge halos that widen lane lines beyond the ground truth.
* **Impact on driving:** Low Precision increases the risk that the Sliding Window histogram or polynomial fit locks onto off-lane noise instead of the true lane marking.

---

### 2.2 Recall (Sensitivity / True Positive Rate)
Measures the **completeness** of our detection: out of all true CARLA ground-truth lane pixels in the BEV image, what fraction did our filter capture?

$$\text{Recall} = \frac{\text{TP}}{\text{TP} + \text{FN}}$$

* **Range:** $[0, 1]$ (higher is better; `1.0` means zero missed lane pixels).
* **What lowers Recall:** Overly strict thresholds (e.g., `hls_l_min = 170` missing worn/faded white paint patches or dimmer far-field markings at $13\text{–}15\text{ m}$), or dark tree shadows crossing a marking.
* **Impact on driving:** Low Recall fragments dashed and solid lines, causing Sliding Windows to drop below their minimum pixel threshold (`minpix`) and lose tracking through curves.

---

### 2.3 F1-Score (Dice Similarity Coefficient)
Combines Precision and Recall into a single balanced score via their **harmonic mean**:

$$\text{F1} = \frac{2 \cdot \text{Precision} \cdot \text{Recall}}{\text{Precision} + \text{Recall}} = \frac{2\,\text{TP}}{2\,\text{TP} + \text{FP} + \text{FN}}$$

* **Range:** $[0, 1]$ (higher is better).
* **Why harmonic mean instead of arithmetic mean:** Unlike $\frac{\text{Precision} + \text{Recall}}{2}$, the harmonic mean strongly penalizes imbalance—if *either* Precision or Recall collapses toward `0`, F1 collapses toward `0`. You can only get a high F1 when **both** Precision and Recall are high.

---

### 2.4 Intersection over Union (IoU / Jaccard Index) — Primary Benchmark Metric
Measures the exact **spatial overlap** between the predicted lane region $P$ and the ground-truth lane region $G$:

$$\text{IoU} = \frac{|P \cap G|}{|P \cup G|} = \frac{\text{TP}}{\text{TP} + \text{FP} + \text{FN}}$$

* **Range:** $[0, 1]$ (higher is better; in clear straight urban conditions, a well-calibrated classical baseline targets $\text{IoU} > 0.80$).
* **Exact mathematical relationship between IoU and F1-Score:**
  Both metrics use the exact same three counts ($\text{TP}, \text{FP}, \text{FN}$), and they are monotonically linked by:
  $$\text{IoU} = \frac{\text{F1}}{2 - \text{F1}}, \qquad \text{F1} = \frac{2\,\text{IoU}}{1 + \text{IoU}}$$
* **Why IoU is strictly harsher than F1 ($\text{IoU} \le \text{F1}$):**
  Look at the denominators: F1 counts $\text{TP}$ **twice** ($2\,\text{TP} + \text{FP} + \text{FN}$), whereas IoU counts $\text{TP}$ only **once** ($\text{TP} + \text{FP} + \text{FN}$). As a result, false positives and false negatives penalize IoU more heavily than F1:
  * $\text{IoU} = 0.50 \iff \text{F1} = 0.667$
  * $\text{IoU} = 0.70 \iff \text{F1} = 0.824$
  * $\text{IoU} = 0.80 \iff \text{F1} = 0.889$

---

### 2.5 Edge-Case Handling (Empty Frames)
In [`LaneEvaluator.compute_metrics`](../tools/lane/baseline/lane_detection/evaluation.py#L83-L120), zero-denominator edge cases (such as an intersection frame with no lane markings at all) are handled explicitly:
* If $\text{TP} + \text{FP} + \text{FN} = 0$ (no ground-truth lane and no predicted pixels): $\text{IoU} = 1.0$, $\text{Precision} = 1.0$, $\text{Recall} = 1.0$, $\text{F1} = 1.0$.
* If $\text{TP} + \text{FP} = 0$ but $\text{FN} > 0$ (filter predicted nothing while lane pixels existed): $\text{Precision} = 0.0$, $\text{Recall} = 0.0$, $\text{IoU} = 0.0$, $\text{F1} = 0.0$.

---

## 3. Dataset Aggregation: Macro vs. Micro Metrics

When evaluating across a recording of $N$ frames (e.g., $N = 50$ frames in `scripts/rgb`), there are two standard ways to aggregate per-frame counts $(\text{TP}_i, \text{FP}_i, \text{FN}_i)$ into a single dataset score. They differ in **whether every frame gets equal weight or every pixel gets equal weight**.

### 3.1 Macro Metrics (Frame-Averaged — Equal Weight per Frame)
Compute each metric **independently on every frame $i$**, then take the unweighted arithmetic mean across all $N$ frames:

$$\text{IoU}_{\text{macro}} = \frac{1}{N} \sum_{i=1}^{N} \text{IoU}_i = \frac{1}{N} \sum_{i=1}^{N} \frac{\text{TP}_i}{\text{TP}_i + \text{FP}_i + \text{FN}_i}$$

$$\text{Precision}_{\text{macro}} = \frac{1}{N} \sum_{i=1}^{N} \text{Precision}_i, \qquad \text{Recall}_{\text{macro}} = \frac{1}{N} \sum_{i=1}^{N} \text{Recall}_i, \qquad \text{F1}_{\text{macro}} = \frac{1}{N} \sum_{i=1}^{N} \text{F1}_i$$

* Every frame contributes exactly $\frac{1}{N}$ ($\frac{1}{50} = 2\%$) to the final number, regardless of how many lane pixels appear in that frame.

### 3.2 Micro Metrics (Global Pixel Total — Equal Weight per Pixel)
Sum all $\text{TP}$, $\text{FP}$, and $\text{FN}$ pixels across all $N$ frames **first** (treating the entire dataset as one single giant image), and compute the ratios **once** at the end:

$$\text{TP}_{\text{tot}} = \sum_{i=1}^{N} \text{TP}_i, \qquad \text{FP}_{\text{tot}} = \sum_{i=1}^{N} \text{FP}_i, \qquad \text{FN}_{\text{tot}} = \sum_{i=1}^{N} \text{FN}_i$$

$$\text{IoU}_{\text{micro}} = \frac{\text{TP}_{\text{tot}}}{\text{TP}_{\text{tot}} + \text{FP}_{\text{tot}} + \text{FN}_{\text{tot}}}, \qquad \text{Precision}_{\text{micro}} = \frac{\text{TP}_{\text{tot}}}{\text{TP}_{\text{tot}} + \text{FP}_{\text{tot}}}, \qquad \text{Recall}_{\text{micro}} = \frac{\text{TP}_{\text{tot}}}{\text{TP}_{\text{tot}} + \text{FN}_{\text{tot}}}$$

$$\text{F1}_{\text{micro}} = \frac{2 \cdot \text{Precision}_{\text{micro}} \cdot \text{Recall}_{\text{micro}}}{\text{Precision}_{\text{micro}} + \text{Recall}_{\text{micro}}} = \frac{2\,\text{TP}_{\text{tot}}}{2\,\text{TP}_{\text{tot}} + \text{FP}_{\text{tot}} + \text{FN}_{\text{tot}}}$$

* Every **pixel** carries equal weight, so frames with many lane pixels dominate the final score.

### 3.3 Why Micro Is Higher Than Macro in Our CARLA Benchmark
Consider two contrasting frame types in our 50-frame dataset:
* **Dense yellow box-junction frames (`000004`–`000007`):** ~`50,000` lane pixels per frame, scoring `IoU ≈ 0.81–0.86`.
* **Sparse intersection-exit frames (`000046`–`000047`):** only ~`900` lane pixels per frame, scoring `IoU ≈ 0.29–0.32`.

In **Micro IoU**, those two sparse frames represent `< 0.5%` of total pixels and barely change the score. In **Macro IoU**, those two frames still carry `4%` ($2/50$) of the weight, pulling Macro IoU lower than Micro IoU (e.g., `0.6652` vs. `0.7037`).

| Perspective | What It Measures | Why We Report It |
| :--- | :--- | :--- |
| **Micro (Global Pixel)** | Overall pixel-classification accuracy across the whole dataset. | Matches standard deep-learning semantic segmentation benchmarks (PyTorch / Cityscapes / U-Net evaluations). |
| **Macro (Frame Mean)** | Frame-by-frame reliability, treating sparse/hard frames as equally important to dense/easy frames. | Better reflects **closed-loop driving safety**, because the car must steer safely through sparse frames (`000046`–`000049`) just as much as dense ones. |

---

## 4. Computational Efficiency & Real-Time Latency Metrics

In [`scripts/evaluate_segmentation.py`](../tools/lane/baseline/scripts/evaluate_segmentation.py#L129-L132), we also measure per-frame execution time across the perception pipeline (`warp_to_bev` + `color_filter.filter`):

* **Per-Frame Latency ($\Delta t_i$, in milliseconds):**
  $$\Delta t_i = (t_{\text{end}, i} - t_{\text{start}, i}) \times 1000\text{ ms}$$
* **Mean Frame Latency ($\overline{\Delta t}$) and Effective Frame Rate ($\text{FPS}$):**
  $$\overline{\Delta t} = \frac{1}{N} \sum_{i=1}^{N} \Delta t_i, \qquad \text{FPS} = \frac{1000}{\overline{\Delta t}}$$

* **Real-Time Constraint:** CARLA publishes camera images at **$20\text{ Hz}$** (a hard budget of **$50\text{ ms/frame}$**), and the final deployment target is the **NVIDIA Jetson Orin Nano (8 GB)** on the Yahboom ROSMASTER R2. Profiling this latency establishes the real-time inference budget that future neural networks (U-Net / ONNX) must respect.
* **Warm-up Note:** Frame `000000` typically shows a one-time initialization spike (`~290–300 ms`) when OpenCV allocates internal thread pools and buffers; steady-state latency is measured on frames `000001`–`000049` (`~23–26 ms`, or ~`40 FPS`).

---

## 5. Summary Table & Downstream Kinematic Metrics (Next Pipeline Stage)

### Pixel-Level Metrics Summary (Active Now)

| Metric | Formula | Sensitive To | Ideal Value |
| :--- | :--- | :--- | :---: |
| **Precision** | $\dfrac{\text{TP}}{\text{TP} + \text{FP}}$ | False alarms (noise, debris, grates, edge halos) | $1.0$ |
| **Recall** | $\dfrac{\text{TP}}{\text{TP} + \text{FN}}$ | Missed lane markings (shadows, faded paint, far field) | $1.0$ |
| **F1-Score** | $\dfrac{2\,\text{TP}}{2\,\text{TP} + \text{FP} + \text{FN}}$ | Imbalance between Precision and Recall | $1.0$ |
| **IoU (Jaccard)** | $\dfrac{\text{TP}}{\text{TP} + \text{FP} + \text{FN}}$ | Both $\text{FP}$ and $\text{FN}$ (strictest overlap metric) | $1.0$ |
| **Latency ($\overline{\Delta t}$)** | $\dfrac{1}{N}\sum_{i=1}^N \Delta t_i$ | CPU/GPU runtime vs. $50\text{ ms}$ ($20\text{ Hz}$) budget | $< 50\text{ ms}$ |

### Downstream Geometric / Kinematic Metrics (Added After Sliding Window & RANSAC)
Once `sliding_window.py` and `polynomial_fit.py` extract the lane centerline polynomial and publish `/perception/lane` ($e_y, e_\psi, \kappa$), the DEDALUS benchmark (Report Page 12) evaluates geometric fidelity over a full lap in CARLA using **Root Mean Square Error (RMSE)** against CARLA's map ground truth:

* **Cross-Track (Lateral) Error RMSE (meters):**
  $$\text{RMSE}_{e_y} = \sqrt{\frac{1}{N} \sum_{i=1}^{N} \left(e_{y,i} - e_{y,i}^{\text{GT}}\right)^2}$$
* **Heading (Orientation) Error RMSE (degrees or radians):**
  $$\text{RMSE}_{e_\psi} = \sqrt{\frac{1}{N} \sum_{i=1}^{N} \left(e_{\psi,i} - e_{\psi,i}^{\text{GT}}\right)^2}$$
