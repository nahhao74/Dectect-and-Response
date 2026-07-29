# AURA — Giai đoạn 2: Xây dựng Mô hình và Kiến trúc Phần mềm

## 1. Mục tiêu

Giai đoạn này xây dựng module:

> **AURA — Adaptive UAV Wind Recognition and Attenuation**

AURA có nhiệm vụ:

1. Xác định Hover hoặc Moving.
2. Dự đoán vận tốc nominal bằng MIMO VARX.
3. Hiệu chỉnh sai số phi tuyến bằng CELU/Sigmoid.
4. Tạo residual.
5. Chuẩn hóa residual.
6. Phát hiện disturbance bằng:
   - Squared Mahalanobis distance.
   - Two-sided CUSUM.
7. Xuất confidence và quality flag.

AURA không trực tiếp:

- Ước lượng lực gió.
- Chọn HGDO/UIO.
- Tạo acceleration compensation.
- Gửi lệnh xuống PX4.

---

# 2. Chính sách phiên bản và ghi đè

Không tạo:

```text
model_v1
model_v2_small
model_best
model_final
model_final_2
```

Chỉ sử dụng:

```text
artifacts/current/
```

Mỗi lần train:

1. Xóa artifact cũ.
2. Train lại toàn bộ.
3. Validate.
4. Chỉ ghi đè `current/` nếu toàn bộ quality gate đạt.
5. Nếu không đạt, giữ artifact hiện tại và trả về lỗi.

Lịch sử thay đổi được quản lý bằng:

- Git commit.
- Dataset manifest hash.
- Training configuration hash.
- Model artifact checksum.

---

# 3. Cấu trúc thư mục

```text
aura/
├── config/
│   ├── model.yaml
│   ├── detector.yaml
│   ├── runtime.yaml
│   └── feature_map.yaml
│
├── artifacts/
│   └── current/
│       ├── varx/
│       ├── nonlinear/
│       ├── detector/
│       ├── normalization/
│       ├── metadata/
│       └── reports/
│
├── src/
│   └── aura/
│       ├── interfaces/
│       │   ├── inputs.py
│       │   └── outputs.py
│       │
│       ├── mode/
│       │   └── mode_manager.py
│       │
│       ├── predictor/
│       │   ├── varx.py
│       │   ├── nonlinear_corrector.py
│       │   └── nominal_predictor.py
│       │
│       ├── residual/
│       │   ├── residual_generator.py
│       │   ├── spatial_whitener.py
│       │   └── temporal_whitener.py
│       │
│       ├── detector/
│       │   ├── mahalanobis.py
│       │   ├── cusum.py
│       │   └── confidence.py
│       │
│       ├── quality/
│       │   ├── data_quality_gate.py
│       │   └── model_domain_gate.py
│       │
│       └── runtime/
│           └── aura_engine.py
│
├── tests/
│   ├── unit/
│   ├── integration/
│   └── regression/
│
└── scripts/
    ├── train_aura.py
    ├── export_aura.py
    └── run_aura_offline.py
```

---

# 4. Chuẩn clean code

## 4.1. Mỗi class chỉ có một trách nhiệm

Không tạo class kiểu:

```python
class AuraEverything:
    ...
```

Phải tách:

```text
ModeManager
VarxPredictor
NonlinearCorrector
ResidualGenerator
SpatialWhitener
MahalanobisDetector
CusumDetector
ConfidenceEstimator
DataQualityGate
AuraEngine
```

## 4.2. Interface rõ ràng

Input:

```python
@dataclass(frozen=True)
class AuraInput:
    timestamp: int
    vx_ref: float
    vy_ref: float
    vx_meas: float
    vy_meas: float
    roll: float
    pitch: float
    yaw: float
    thrust: float
    estimator_valid: bool
    actuator_saturated: bool
    sample_is_new: bool
```

Output:

```python
@dataclass(frozen=True)
class AuraOutput:
    timestamp: int
    mode: str
    vx_hat: float
    vy_hat: float
    residual_x: float
    residual_y: float
    mahalanobis_score: float
    cusum_score: float
    confidence: float
    wind_active: bool
    data_quality: float
    valid: bool
```

## 4.3. Không dùng global mutable state

Không cho phép:

```python
GLOBAL_CUSUM = ...
GLOBAL_MODE = ...
```

Mọi state phải nằm trong object.

## 4.4. Không hard-code tham số

Tất cả threshold và gain nằm trong YAML.

## 4.5. Không cấp phát động trong runtime C++

Khi export sang runtime:

- Fixed-size arrays.
- Preallocated history buffers.
- Không `new`/`delete`.
- Không string processing trong control loop.
- Không file I/O trong update.

---

# 5. Step 1 — Chốt feature set

## 5.1. Feature tối thiểu

Output VARX:

\[
\mathbf y_k=
\begin{bmatrix}
v_{x,k}\\
v_{y,k}
\end{bmatrix}
\]

Exogenous input tối thiểu:

\[
\mathbf u_k=
\begin{bmatrix}
v_{x,ref,k}\\
v_{y,ref,k}
\end{bmatrix}
\]

## 5.2. Feature khuyến nghị

```text
vx_ref
vy_ref
roll
pitch
yaw
thrust
optional ax_ref
optional ay_ref
optional command_delta
```

## 5.3. Không thêm feature nếu không chứng minh được lợi ích

Mỗi feature mới phải chứng minh:

- Giảm validation RMSE.
- Không tăng runtime vượt budget.
- Không làm model phụ thuộc tín hiệu không ổn định.
- Có trên PX4 runtime.

### Trạng thái tiến độ

- [ ] Danh sách feature được khóa.
- [ ] Unit của từng feature được ghi.
- [ ] Frame của từng feature được ghi.
- [ ] Normalization được xác định.
- [ ] Feature availability runtime được xác minh.

---

# 6. Step 2 — Xây dựng Mode Manager

## 6.1. Luật

Hover:

\[
\|\mathbf v_{ref,xy}\|<v_H
\]

Moving:

\[
\|\mathbf v_{ref,xy}\|>v_M
\]

với:

\[
v_M>v_H
\]

## 6.2. Hysteresis

```text
HOVER → MOVING: N_enter mẫu
MOVING → HOVER: N_exit mẫu
```

## 6.3. Yêu cầu

- Dựa trên command, không dựa trên velocity thực.
- Không đổi mode do gió đẩy.
- Có startup mode rõ ràng.
- Có test chuyển mode.
- Không reset VARX history đột ngột.
- Có xử lý command mất dữ liệu.

### Trạng thái tiến độ

- [ ] Mode thresholds được xác định.
- [ ] Hysteresis được cài đặt.
- [ ] Unit tests đạt.
- [ ] Không chattering trong log nominal.
- [ ] Không đổi sai mode dưới gust.

---

# 7. Step 3 — Xây dựng MIMO VARX

## 7.1. Mô hình

\[
\hat{\mathbf y}^{lin}_k
=
\sum_{i=1}^{n_a}A_i\mathbf y_{k-i}
+
\sum_{j=0}^{n_b}B_j\mathbf u_{k-j}
+
\mathbf c
\]

## 7.2. Chọn bậc

Thử tập ứng viên nhỏ:

```text
na ∈ {1,2,3,4}
nb ∈ {0,1,2,3}
```

Không mở rộng vô hạn.

## 7.3. Huấn luyện

Khuyến nghị:

- Least squares hoặc ridge regression.
- Huber loss nếu có outlier.
- Standardization nhất quán.
- Regularization để tránh hệ số quá lớn.

## 7.4. Tách model theo mode

Thử hai phương án:

### Phương án A

Một model chung có mode feature.

### Phương án B

Hai model riêng:

```text
VARX_HOVER
VARX_MOVING
```

Ưu tiên phương án nào:

- RMSE tốt hơn.
- Runtime vẫn đạt.
- Chuyển mode không tạo discontinuity.
- Dễ quản lý hơn.

## 7.5. Phải đạt

- Ổn định khi free-run ngắn hạn.
- Không hệ số bất thường.
- Không rank deficiency.
- Residual mean nhỏ và ổn định.
- Không overfit.

### Trạng thái tiến độ

- [ ] Candidate orders đã chạy.
- [ ] Model được chọn theo validation.
- [ ] Coefficient condition được kiểm tra.
- [ ] Free-run test đạt.
- [ ] Runtime estimate đạt.

---

# 8. Step 4 — Xây dựng CELU/Sigmoid Corrector

## 8.1. Vai trò

Mô hình phi tuyến chỉ học phần residual còn lại của VARX:

\[
\Delta\hat{\mathbf y}^{nl}
=
f_\theta(\mathbf z_k)
\]

Dự đoán cuối:

\[
\hat{\mathbf y}
=
\hat{\mathbf y}^{lin}
+
\Delta\hat{\mathbf y}^{nl}
\]

## 8.2. Kiến trúc nhỏ

Khuyến nghị bắt đầu:

```text
Input
→ Dense 8 hoặc 16
→ CELU
→ Dense 8
→ CELU hoặc Sigmoid tùy cấu trúc
→ Dense 2 Linear
```

Không dùng GRU.

Không dùng mạng quá sâu.

## 8.3. Input

Có thể gồm:

```text
VARX output
current command
command delta
attitude
thrust
selected recent residual features
```

Không dùng hidden recurrent state.

## 8.4. Loss

\[
L
=
\mathrm{MSE}(\mathbf y,\hat{\mathbf y})
+
\lambda\|\theta\|_2^2
\]

Có thể dùng Huber loss.

## 8.5. Output protection

Bắt buộc:

\[
|\Delta\hat v_x|\le \Delta v_{max}
\]

\[
|\Delta\hat v_y|\le \Delta v_{max}
\]

Nếu input ngoài miền:

```text
fallback về VARX output
```

## 8.6. Phải đạt

- Cải thiện validation RMSE có ý nghĩa.
- Không làm xấu test set.
- Không làm tăng residual autocorrelation.
- Không tăng runtime quá budget.
- Không tạo spike.
- Không NaN/Inf.

### Trạng thái tiến độ

- [ ] Architecture được khóa.
- [ ] Training reproducible.
- [ ] CELU correction giới hạn.
- [ ] Domain gate được cài đặt.
- [ ] So sánh VARX-only vs VARX–CELU hoàn tất.

---

# 9. Step 5 — Xây dựng Residual Generator

\[
\mathbf r_k
=
\mathbf y_k-\hat{\mathbf y}_k
\]

Yêu cầu:

- Chỉ tạo residual khi velocity sample mới.
- Same timestamp.
- Không sử dụng prediction cũ với measurement mới.
- Không cập nhật detector khi input invalid.
- Ghi rõ residual frame.

### Trạng thái tiến độ

- [ ] Timestamp guard hoàn tất.
- [ ] Duplicate sample guard hoàn tất.
- [ ] Invalid sample guard hoàn tất.
- [ ] Unit tests hoàn tất.

---

# 10. Step 6 — Xây dựng Spatial Whitener

Mỗi mode:

\[
\boldsymbol\mu_m,\boldsymbol\Sigma_m
\]

Cholesky:

\[
\boldsymbol\Sigma_m=L_mL_m^T
\]

Whitened residual:

\[
\mathbf z_k
=
L_m^{-1}
(\mathbf r_k-\boldsymbol\mu_m)
\]

Yêu cầu:

- Covariance positive definite.
- Có regularization:

\[
\Sigma_{reg}=\Sigma+\epsilon I
\]

- Precompute inverse/Cholesky.
- Không nghịch đảo online.
- Thống kê lấy từ nominal train set.
- Validation/test không dùng để fit covariance.

### Trạng thái tiến độ

- [ ] Mean/covariance Hover được tính.
- [ ] Mean/covariance Moving được tính.
- [ ] Positive-definite check đạt.
- [ ] Whitening quality được kiểm tra.
- [ ] Artifact được export.

---

# 11. Step 7 — Kiểm tra temporal autocorrelation

Spatial whitening không loại autocorrelation.

Phải kiểm tra:

- ACF.
- PACF.
- Ljung–Box.
- Cross-correlation theo lag.

Nếu residual còn tương quan rõ:

1. Tăng bậc VARX hợp lý.
2. Sửa feature.
3. Hoặc thêm temporal prewhitener nhỏ.

Không được dùng một filter dài gây latency lớn.

### Trạng thái tiến độ

- [ ] ACF Hover được kiểm tra.
- [ ] ACF Moving được kiểm tra.
- [ ] Ljung–Box được chạy.
- [ ] Quyết định có/không temporal prewhitener.
- [ ] Detector threshold được tune đúng theo residual cuối.

---

# 12. Step 8 — Xây dựng Mahalanobis Detector

\[
J_k
=
(\mathbf r_k-\mu_m)^T
Q_m
(\mathbf r_k-\mu_m)
\]

với:

\[
Q_m=\Sigma_m^{-1}
\]

Yêu cầu:

- Threshold riêng cho Hover và Moving.
- Có debounce 1–2 mẫu nếu cần.
- Có command-change scheduling cho Moving.
- Không gọi sai là NIS nếu không có innovation covariance động.

### Trạng thái tiến độ

- [ ] Threshold Hover được chọn.
- [ ] Threshold Moving được chọn.
- [ ] Debounce được chọn.
- [ ] Command-change gate được cài.
- [ ] False alarm nominal được đo.

---

# 13. Step 9 — Xây dựng Two-sided CUSUM

\[
S^+_{i,k}
=
\max(0,S^+_{i,k-1}+z_{i,k}-\kappa_m)
\]

\[
S^-_{i,k}
=
\max(0,S^-_{i,k-1}-z_{i,k}-\kappa_m)
\]

Yêu cầu:

- Tham số riêng cho Hover/Moving.
- Chỉ cập nhật khi có sample mới.
- Có reset/decay.
- Có freeze khi data invalid.
- Không reset cứng khi mode chuyển nếu disturbance vẫn tồn tại; dùng chuyển mềm.
- Tuning theo thời gian thực, không chỉ số mẫu.

### Trạng thái tiến độ

- [ ] \(\kappa_H,\kappa_M\) được tune.
- [ ] Threshold được tune.
- [ ] Decay/reset được cài.
- [ ] Duplicate-sample guard đạt.
- [ ] Steady-wind detection đạt.

---

# 14. Step 10 — Xây dựng Confidence Estimator

\[
g_k
=
\max(c_M,c_C)
\]

Yêu cầu:

- Output trong \([0,1]\).
- Có rate limiter.
- Có clear hysteresis.
- Nhân với data quality.
- Không bật 1.0 tức thời từ một spike invalid.

### Trạng thái tiến độ

- [ ] Confidence mapping được xác định.
- [ ] Rate limit được cài.
- [ ] Clear logic được cài.
- [ ] Quality coupling được cài.
- [ ] Không chattering.

---

# 15. Step 11 — Xây dựng Quality Gates

## DataQualityGate

Kiểm tra:

```text
timestamp age
new sample
estimator valid
sensor reset
actuator saturation
takeoff/landing
command availability
```

## ModelDomainGate

Kiểm tra:

```text
feature min/max
Mahalanobis distance trong feature space
attitude range
velocity range
thrust range
```

Khi không đạt:

- Không cập nhật detector.
- Không tăng confidence.
- Có thể fallback VARX-only.
- Output `valid=false` nếu nghiêm trọng.

### Trạng thái tiến độ

- [ ] Data quality rules hoàn tất.
- [ ] Model domain rules hoàn tất.
- [ ] Edge-case tests đạt.
- [ ] Fallback được kiểm tra.

---

# 16. Step 12 — Xây dựng AuraEngine

```python
class AuraEngine:
    def update(self, sample: AuraInput) -> AuraOutput:
        quality = self.quality_gate.evaluate(sample)

        mode = self.mode_manager.update(sample)

        prediction = self.predictor.predict(sample, mode)

        if not quality.allow_residual:
            return self.safe_output(sample, mode, prediction, quality)

        residual = self.residual_generator.compute(sample, prediction)

        whitened = self.whitener.transform(residual, mode)

        mahal = self.mahalanobis.update(whitened, sample, mode)
        cusum = self.cusum.update(whitened, sample, mode)

        confidence = self.confidence.update(
            mahal,
            cusum,
            quality
        )

        return AuraOutput(...)
```

Yêu cầu:

- Hàm `update()` deterministic.
- Không side-effect ngoài state nội.
- Không logging blocking.
- Không exception chưa xử lý trong runtime.
- Không dynamic allocation trong C++ target.

### Trạng thái tiến độ

- [ ] Interface hoàn tất.
- [ ] Integration test hoàn tất.
- [ ] Runtime deterministic.
- [ ] Safe output được kiểm tra.

---

# 17. Step 13 — Export model

Artifact:

```text
artifacts/current/
├── varx/
│   ├── A.npy
│   ├── B.npy
│   └── c.npy
├── nonlinear/
│   ├── weights.bin
│   ├── normalization.json
│   └── architecture.json
├── detector/
│   ├── hover_stats.json
│   ├── moving_stats.json
│   └── thresholds.json
└── metadata/
    ├── dataset_manifest_hash.txt
    ├── git_commit.txt
    └── artifact_checksum.txt
```

Yêu cầu:

- C/C++ export test.
- Python vs C++ output matching.
- Sai số số học trong tolerance.
- Atomic replace `artifacts/current/`.

### Trạng thái tiến độ

- [ ] Artifact schema hoàn tất.
- [ ] Export script hoàn tất.
- [ ] Python/C++ parity test đạt.
- [ ] Atomic overwrite đạt.
- [ ] Checksum được sinh.

---

# 18. Ngân sách runtime

Tại 100 Hz:

| Thành phần | Average mục tiêu |
|---|---:|
| Mode manager | < 0.05 ms |
| VARX | < 0.2 ms |
| CELU | < 0.7 ms |
| Residual/whitening | < 0.15 ms |
| Mahalanobis | < 0.05 ms |
| CUSUM | < 0.05 ms |
| Quality/confidence | < 0.1 ms |
| Toàn AURA | < 1.5 ms |

Worst-case:

\[
<4\text{ ms}
\]

---

# 19. Tiêu chí hoàn tất giai đoạn xây dựng

- [ ] Feature set khóa.
- [ ] Mode Manager hoàn tất.
- [ ] VARX hoàn tất.
- [ ] CELU/Sigmoid hoàn tất.
- [ ] Residual generator hoàn tất.
- [ ] Spatial whitening hoàn tất.
- [ ] Temporal correlation được kiểm tra.
- [ ] Mahalanobis hoàn tất.
- [ ] CUSUM hoàn tất.
- [ ] Confidence hoàn tất.
- [ ] Quality gates hoàn tất.
- [ ] AuraEngine hoàn tất.
- [ ] Unit tests đạt.
- [ ] Integration tests đạt.
- [ ] Export C/C++ đạt.
- [ ] Runtime budget đạt.
- [ ] Artifact hiện tại được ghi đè atomic.
- [ ] Không có phiên bản nhỏ.

---

# 20. Definition of Done

> Giai đoạn xây dựng AURA hoàn tất khi cùng một dataset và configuration tạo ra cùng model artifact, Python và C++ cho kết quả tương đương, toàn bộ module chạy đúng 100 Hz trong ngân sách thời gian, và `artifacts/current/` chỉ được ghi đè khi tất cả quality gate đều đạt.
