# Module 1 — AeroDynaSense
## Nominal Dynamics Prediction and Wind Disturbance Detection

### 1. Mục tiêu

**AeroDynaSense** là module đầu vào của pipeline, chịu trách nhiệm:

1. Xác định trạng thái vận hành ngang của UAV: **Hover** hoặc **Moving**.
2. Dự đoán phản ứng vận tốc danh định bằng mô hình **MIMO VARX–CELU/Sigmoid**.
3. Tạo residual giữa vận tốc đo và vận tốc dự đoán.
4. Phát hiện disturbance bằng hai nhánh:
   - Squared Mahalanobis distance cho disturbance lớn, đột ngột.
   - Two-sided CUSUM cho disturbance nhỏ nhưng kéo dài.
5. Xuất `wind_active`, `confidence` và residual đã chuẩn hóa cho module observer.

Module này **không trực tiếp ước lượng lực gió** và **không tạo lệnh bù**.

---

## 2. Vai trò trong pipeline

```text
Command + measured states
          ↓
AeroDynaSense
          ↓
mode + residual + confidence
          ↓
AeroDisturb Observer Core
```

---

## 3. Đầu vào bắt buộc

### 3.1. Lệnh điều khiển tức thời

```text
vx_ref
vy_ref
optional: ax_ref, ay_ref
optional: yaw_ref hoặc yaw_rate_ref
timestamp_command
```

Moving được hiểu là bám lệnh tức thời, không có quỹ đạo điểm–đích.

### 3.2. Trạng thái đo

```text
vx_meas
vy_meas
optional: ax_meas, ay_meas
roll
pitch
yaw
thrust hoặc thrust_setpoint
timestamp_state
estimator_valid
```

### 3.3. Trạng thái hệ thống

```text
armed
landed
takeoff_phase
actuator_saturation
position_estimator_reset
sensor_dropout
```

---

## 4. Đầu ra

```text
mode ∈ {HOVER, MOVING}
v_hat = [vx_hat, vy_hat]
residual = [rx, ry]
residual_whitened = [zx, zy]
mahalanobis_score
cusum_state
wind_active
confidence ∈ [0,1]
data_quality
timestamp_output
```

---

## 5. Tần số lấy mẫu và tần số xử lý

| Thành phần | Tần số |
|---|---:|
| IMU/attitude cache | 200–250 Hz hoặc native PX4 |
| Velocity input | 50–100 Hz, ưu tiên 100 Hz |
| Command input | 50–100 Hz |
| State synchronization | 100 Hz |
| Hover/Moving manager | 50 Hz |
| VARX–CELU predictor | 100 Hz |
| Residual generation | 100 Hz |
| Mahalanobis detector | 100 Hz |
| CUSUM detector | 100 Hz |
| Diagnostic summary | 10–20 Hz |

### Quy tắc quan trọng

Detector chỉ được cập nhật khi có một residual mới và hợp lệ.

Nếu velocity chỉ có dữ liệu mới ở 50 Hz thì:

- Predictor có thể chạy 100 Hz.
- Nhưng Mahalanobis/CUSUM không được tích lũy lặp lại cùng một mẫu.
- Hoặc toàn bộ prediction–detection chuyển xuống 50 Hz.

---

## 6. Yêu cầu đồng bộ dữ liệu

Một state snapshot hợp lệ phải thỏa:

```text
|timestamp_state - timestamp_command| < 10 ms
state_age < 15 ms
velocity_sample_new = true
estimator_valid = true
```

Không cập nhật detector khi:

- Sensor reset.
- Position estimator reset.
- Mất mẫu.
- UAV đang takeoff/landing transient.
- Actuator hoặc tilt đang saturation mạnh.
- Input nằm ngoài miền dữ liệu huấn luyện của VARX–CELU.

---

## 7. Kiến trúc toán học

### 7.1. Mode Manager

Hover:

\[
\|\mathbf v_{\mathrm{ref},xy}\| < v_H
\]

Moving:

\[
\|\mathbf v_{\mathrm{ref},xy}\| > v_M
\]

với:

\[
v_M > v_H
\]

Để chống chattering:

```text
HOVER → MOVING: điều kiện đúng N_enter mẫu
MOVING → HOVER: điều kiện đúng N_exit mẫu
```

Nên chọn:

\[
N_{\mathrm{exit}} > N_{\mathrm{enter}}
\]

---

### 7.2. MIMO VARX

\[
\hat{\mathbf y}^{lin}_k
=
\sum_{i=1}^{n_a}A_i\mathbf y_{k-i}
+
\sum_{j=0}^{n_b}B_j\mathbf u_{k-j}
+
\mathbf c
\]

Trong đó:

\[
\mathbf y_k =
\begin{bmatrix}
v_{x,k}\\
v_{y,k}
\end{bmatrix}
\]

\[
\mathbf u_k =
\begin{bmatrix}
v_{x,ref,k}\\
v_{y,ref,k}\\
\text{optional control/state features}
\end{bmatrix}
\]

---

### 7.3. CELU/Sigmoid nonlinear correction

\[
\Delta\hat{\mathbf y}^{nl}_k
=
f_{\theta}
(
\hat{\mathbf y}^{lin}_k,
\mathbf x_k,
\mathbf u_k
)
\]

\[
\hat{\mathbf y}_k
=
\hat{\mathbf y}^{lin}_k
+
\Delta\hat{\mathbf y}^{nl}_k
\]

Yêu cầu:

- VARX và CELU phải dùng cùng timestamp.
- Không tách VARX 250 Hz và CELU 50 Hz.
- Input phải được chuẩn hóa đúng như lúc training.
- Output phải có clipping và kiểm tra miền hợp lệ.

---

### 7.4. Residual

\[
\mathbf r_k
=
\mathbf y_k-\hat{\mathbf y}_k
\]

\[
\mathbf r_k
=
\begin{bmatrix}
r_{x,k}\\
r_{y,k}
\end{bmatrix}
\]

Mỗi mode có thống kê riêng:

\[
\boldsymbol\mu_H,\boldsymbol\Sigma_H
\]

\[
\boldsymbol\mu_M,\boldsymbol\Sigma_M
\]

---

### 7.5. Spatial whitening

\[
\boldsymbol\Sigma_m
=
L_mL_m^T
\]

\[
\mathbf z_k
=
L_m^{-1}
(\mathbf r_k-\boldsymbol\mu_m)
\]

Lưu ý: Cholesky chỉ loại bỏ tương quan giữa các trục tại cùng một thời điểm. Nó không loại bỏ autocorrelation theo thời gian.

Cần kiểm tra ACF/Ljung–Box offline. Nếu residual còn tương quan thời gian, bổ sung AR/VAR prewhitener nhỏ.

---

### 7.6. Squared Mahalanobis detector

\[
J_k
=
(\mathbf r_k-\boldsymbol\mu_m)^T
\boldsymbol\Sigma_m^{-1}
(\mathbf r_k-\boldsymbol\mu_m)
\]

Không nghịch đảo ma trận online. Lưu trước:

\[
Q_m=\boldsymbol\Sigma_m^{-1}
\]

Detector nhanh kích hoạt khi:

\[
J_k>h_{M,m}
\]

trong `N_fast` mẫu hợp lệ.

---

### 7.7. Two-sided CUSUM

\[
S_{i,k}^{+}
=
\max
\left(
0,
S_{i,k-1}^{+}
+
z_{i,k}
-
\kappa_m
\right)
\]

\[
S_{i,k}^{-}
=
\max
\left(
0,
S_{i,k-1}^{-}
-
z_{i,k}
-
\kappa_m
\right)
\]

với:

\[
i\in\{x,y\}
\]

\[
S_{\max,k}
=
\max(S_x^+,S_x^-,S_y^+,S_y^-)
\]

Kích hoạt khi:

\[
S_{\max,k}>h_{C,m}
\]

---

### 7.8. Confidence

\[
c_M
=
\operatorname{sat}
\left(
\frac{J_k-h_{M,clear}}
{h_{M,detect}-h_{M,clear}}
\right)
\]

\[
c_C
=
\operatorname{sat}
\left(
\frac{S_{\max,k}-h_{C,clear}}
{h_{C,detect}-h_{C,clear}}
\right)
\]

\[
g_k=\max(c_M,c_C)
\]

Sau đó áp dụng rate limit.

---

## 8. Moving command-change scheduling

Do Moving chỉ có lệnh tức thời, thay đổi command có thể tạo residual lớn nhưng không phải gió.

\[
\Delta\mathbf v_{\mathrm{ref},k}
=
\mathbf v_{\mathrm{ref},k}
-
\mathbf v_{\mathrm{ref},k-1}
\]

Khi:

\[
\|\Delta\mathbf v_{\mathrm{ref},k}\|
\]

lớn, thực hiện một trong hai cách:

### Cách 1 — Scheduling covariance

\[
\boldsymbol\Sigma_{M,k}
=
\boldsymbol\Sigma_{M,0}
+
q_v\|\Delta\mathbf v_{\mathrm{ref},k}\|^2I
\]

### Cách 2 — Scheduling threshold

\[
h_{M,k}
=
h_{M,0}
+
k_v\|\Delta\mathbf v_{\mathrm{ref},k}\|
\]

Không tắt detector hoàn toàn khi command thay đổi.

---

## 9. Chất lượng dữ liệu

### 9.1. Quality score đề xuất

```text
data_quality = 1.0
```

Giảm chất lượng khi:

- State age lớn.
- Command-state skew lớn.
- Velocity variance bất thường.
- Estimator reset.
- Saturation.
- Predictor input ngoài miền huấn luyện.

Nếu:

```text
data_quality < 0.5
```

thì:

- Không cập nhật CUSUM.
- Không cho tăng confidence.
- Giữ hoặc giảm dần confidence hiện tại.

---

## 10. Ngân sách tính toán

Tại 100 Hz:

\[
T_s=10\text{ ms}
\]

Mục tiêu module:

| Chỉ tiêu | Yêu cầu |
|---|---:|
| Average execution | < 1.5 ms |
| 99th percentile | < 3 ms |
| Worst-case execution | < 4 ms |
| Deadline miss | 0 |
| Output age | < 15 ms |

Nếu vượt tải:

1. Giảm diagnostics.
2. Tối ưu CELU bằng fixed-size arrays.
3. Precompute covariance inverse.
4. Không giảm detector trước khi kiểm tra tốc độ velocity input.
5. Có thể chuyển toàn module xuống 50 Hz nếu nguồn velocity chỉ 50 Hz.

---

## 11. Kiến trúc phần mềm

Đề xuất class/module:

```cpp
class AeroDynaSense {
public:
    DynaSenseOutput update(const StateSnapshot& state,
                           const InstantCommand& command);

private:
    ModeManager mode_manager;
    VarxPredictor varx;
    NonlinearCorrector celu;
    ResidualFilter residual_filter;
    MahalanobisDetector mahalanobis;
    CusumDetector cusum;
    QualityGate quality_gate;
};
```

Không cấp phát động trong `update()`.

Sử dụng:

- Fixed-size arrays.
- Preallocated buffers.
- Atomic latest-snapshot pointer.
- Không ghi log trực tiếp trong control thread.

---

## 12. Tiêu chí nghiệm thu

### Predictor

- RMSE nominal đáp ứng mục tiêu đã định.
- Không tăng lỗi khi chuyển Hover/Moving.
- Không NaN/Inf.
- Output không vượt giới hạn vật lý.

### Detector

- False alarms/hour trong điều kiện nominal.
- Detection delay cho gust.
- Detection delay cho steady wind.
- Precision, recall, F1.
- Không false alarm quá mức khi step command.
- Không tích lũy lại cùng một velocity sample.

### Real-time

- Không deadline miss trong tối thiểu 30 phút.
- CPU headroom toàn hệ thống còn ít nhất 40%.
- Không có memory growth.

---

## 13. Giao diện với module tiếp theo

Xuất dữ liệu:

```cpp
struct DynaSenseOutput {
    uint64_t timestamp;
    FlightModeXY mode;
    Vector2f velocity_predicted;
    Vector2f residual;
    Vector2f residual_whitened;
    float mahalanobis_score;
    float cusum_score;
    float confidence;
    float data_quality;
    bool wind_active;
    bool valid;
};
```
