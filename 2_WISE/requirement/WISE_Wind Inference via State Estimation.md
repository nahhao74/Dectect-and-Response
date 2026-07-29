# Module 2 — AeroDisturb Observer Core
## Parallel Wind Disturbance Estimation with HGDO and Lipschitz UIO

### 1. Mục tiêu

**AeroDisturb Observer Core** chịu trách nhiệm ước lượng liên tục vector disturbance ngang:

\[
\hat{\mathbf d}_{xy}
=
\begin{bmatrix}
\hat d_x\\
\hat d_y
\end{bmatrix}
\]

Module chạy song song:

1. **HGDO** — ưu tiên phản ứng nhanh và robustness với model mismatch.
2. **Lipschitz UIO** — ưu tiên khả năng tái tạo unknown input có cấu trúc và precision.

Module này:

- Không xác định Hover/Moving.
- Không tạo residual detector chính.
- Không trực tiếp gửi lệnh xuống PX4.
- Chỉ xuất disturbance estimate, validity và quality metric.

---

## 2. Vai trò trong pipeline

```text
State + command + residual context
                  ↓
AeroDisturb Observer Core
      ┌───────────┴───────────┐
      ↓                       ↓
     HGDO                Lipschitz UIO
      └───────────┬───────────┘
                  ↓
estimate + validity + disagreement
```

---

## 3. Đầu vào bắt buộc

```text
timestamp
vx, vy
ax, ay hoặc specific force
roll, pitch, yaw
angular rate nếu mô hình cần
thrust hoặc thrust_setpoint
instant command
mass estimate cố định
mode từ AeroDynaSense
residual từ AeroDynaSense
data_quality
```

Đầu vào observer phải dùng cùng state snapshot hoặc snapshot gần nhất với sai lệch thời gian được kiểm soát.

---

## 4. Đầu ra

```text
d_hat_hgdo = [dx_hgdo, dy_hgdo]
d_hat_uio  = [dx_uio, dy_uio]
hgdo_valid
uio_valid
hgdo_quality
uio_quality
observer_disagreement
execution_time_hgdo
execution_time_uio
timestamp_hgdo
timestamp_uio
```

---

## 5. Định nghĩa disturbance

Phải chọn một định nghĩa thống nhất.

### Trường hợp A — Observer ước lượng gia tốc nhiễu

\[
\dot{\mathbf v}
=
\mathbf f(\mathbf x,\mathbf u)
+
\mathbf d_a
\]

Output:

\[
\hat{\mathbf d}
=
\hat{\mathbf d}_a
\quad [m/s^2]
\]

### Trường hợp B — Observer ước lượng lực nhiễu

\[
m\dot{\mathbf v}
=
\mathbf F_{nominal}
+
\mathbf F_w
\]

Output:

\[
\hat{\mathbf d}
=
\hat{\mathbf F}_w
\quad [N]
\]

Không được trộn hai đơn vị giữa HGDO và UIO.

Khuyến nghị: chuẩn hóa cả hai observer cùng xuất **gia tốc disturbance ngang** để dễ so sánh và bù.

---

## 6. Tần số xử lý

| Thành phần | Tần số mặc định | Tùy chọn |
|---|---:|---:|
| HGDO | 100 Hz | Benchmark 200 Hz |
| Lipschitz UIO | 100 Hz | 50 Hz nếu CPU yếu |
| Observer comparison | 100 Hz | — |
| Diagnostic summary | 10–20 Hz | — |
| LMI solving | Offline | Không chạy online |

### Quy tắc

Để so sánh công bằng ban đầu:

\[
f_{HGDO}=f_{UIO}=100\text{ Hz}
\]

Nếu HGDO chạy 200 Hz:

- Output sang compensator vẫn có thể giữ 100 Hz.
- Gain và mô hình rời rạc phải thiết kế lại cho \(T_s=5\) ms.
- Chỉ giữ 200 Hz nếu cải thiện closed-loop rõ rệt.

---

## 7. Kiến trúc toán học chung

Mô hình ngang:

\[
\dot{\mathbf x}
=
\mathbf f(\mathbf x,\mathbf u)
+
E\mathbf d
\]

\[
\mathbf y=C\mathbf x
\]

Trong đó:

- \(\mathbf x\): trạng thái động học ngang.
- \(\mathbf u\): input điều khiển/thrust/attitude.
- \(\mathbf d\): disturbance chưa biết.
- \(E\): ma trận phân bố disturbance.
- \(\mathbf y\): trạng thái đo.

---

## 8. HGDO

### 8.1. Dạng tổng quát

Một dạng mô tả:

\[
\dot{\hat{\mathbf x}}
=
\mathbf f(\hat{\mathbf x},\mathbf u)
+
L_\epsilon
(\mathbf y-\hat{\mathbf y})
\]

Disturbance estimate được tái tạo từ correction term hoặc augmented state:

\[
\hat{\mathbf d}_{HGDO}
=
\mathcal H
(
\mathbf y-\hat{\mathbf y},
\hat{\mathbf x},
\mathbf u
)
\]

### 8.2. Yêu cầu thiết kế

- Gain đủ nhanh nhưng không khuếch đại noise quá mức.
- Rời rạc hóa đúng với \(T_s\).
- Khởi tạo state gần trạng thái đo.
- Có correction-term saturation.
- Có output saturation.
- Có startup confidence ramp.
- Có stale-data protection.

### 8.3. Chống peaking

Pipeline tối thiểu:

```text
Observer correction
      ↓
internal correction saturation
      ↓
disturbance estimate
      ↓
physical saturation
      ↓
rate limiter
      ↓
validity check
```

Giới hạn:

\[
\|\hat{\mathbf d}_{HGDO}\|
\le d_{max}
\]

\[
\|\Delta \hat{\mathbf d}_{HGDO}\|
\le \dot d_{max}T_s
\]

Trong thời gian startup:

\[
g_{startup}(t)
\in [0,1]
\]

tăng dần thay vì bật estimate ngay lập tức.

### 8.4. Quality metric HGDO

Giảm chất lượng khi:

- Innovation lớn nhưng dao động đổi dấu nhanh.
- Output thường xuyên saturation.
- Peaking flag bật.
- Input timestamp cũ.
- Estimate derivative vượt giới hạn.
- Sensor noise tăng.

Ví dụ:

\[
q_H
=
q_{data}
\cdot
q_{sat}
\cdot
q_{age}
\cdot
q_{smooth}
\]

---

## 9. Lipschitz UIO

### 9.1. Mô hình phi tuyến

\[
\dot{\mathbf x}
=
A\mathbf x
+
\phi(\mathbf x,\mathbf u)
+
B\mathbf u
+
E\mathbf d
\]

\[
\mathbf y=C\mathbf x
\]

Giả định:

\[
\|\phi(\mathbf x_1,\mathbf u)
-
\phi(\mathbf x_2,\mathbf u)\|
\le
\gamma
\|\mathbf x_1-\mathbf x_2\|
\]

với \(\gamma\) là Lipschitz bound trong miền vận hành.

### 9.2. Observer

\[
\dot{\hat{\mathbf x}}
=
A\hat{\mathbf x}
+
\phi(\hat{\mathbf x},\mathbf u)
+
B\mathbf u
+
L(\mathbf y-C\hat{\mathbf x})
\]

Unknown input được tái tạo bằng cấu trúc UIO đã thiết kế:

\[
\hat{\mathbf d}_{UIO}
=
\mathcal U
(
\mathbf y,
\hat{\mathbf x},
\mathbf u
)
\]

### 9.3. LMI

LMI chỉ được giải offline để tìm:

\[
P,\ R,\ L
\]

Runtime chỉ sử dụng gain đã tính.

Không giải LMI ở 50 Hz hoặc 100 Hz.

### 9.4. Yêu cầu thiết kế

- Kiểm tra observability.
- Kiểm tra điều kiện rank của unknown input.
- Xác định miền hợp lệ của Lipschitz bound.
- Thiết kế nhiều gain offline nếu cần gain scheduling.
- Không extrapolate ngoài vùng vận tốc/attitude đã xác minh.
- Có model-domain validity flag.

### 9.5. Quality metric UIO

Giảm chất lượng khi:

- State vượt miền Lipschitz.
- Model mismatch tăng.
- Residual observer tăng.
- Matrix condition xấu.
- Input timestamp cũ.
- Estimate vượt giới hạn vật lý.

---

## 10. Chạy song song và A/B test

Trong giai đoạn đánh giá:

```text
HGDO chạy liên tục
UIO chạy liên tục
```

Chỉ một observer được chọn đưa vào compensator trong mỗi test.

Các cấu hình:

1. Compensation OFF.
2. HGDO active.
3. UIO active.
4. HGDO active, UIO logging.
5. UIO active, HGDO logging.

Không fusion ngay từ đầu.

---

## 11. Observer disagreement

\[
e_{HU}
=
\|
\hat{\mathbf d}_{HGDO}
-
\hat{\mathbf d}_{UIO}
\|
\]

Nếu:

\[
e_{HU}>e_{max}
\]

thì:

- Đánh dấu uncertainty cao.
- Không tự động trung bình hai output.
- Giảm gain bù ở module tiếp theo.
- Log event.
- Ưu tiên observer đã được chọn trong test nhưng có giới hạn an toàn.

---

## 12. Validity logic

Một observer output hợp lệ khi:

```text
finite(output) = true
timestamp_age < 20 ms
norm(output) < physical_limit
rate(output) < derivative_limit
input_quality >= threshold
observer_internal_state_valid = true
```

Nếu output không hợp lệ:

- Không giữ vô hạn estimate cũ.
- Đánh dấu invalid.
- Module bù sẽ giảm dần compensation về 0 hoặc chuyển observer dự phòng.

---

## 13. Ngân sách tính toán

Tại 100 Hz:

| Thành phần | Average | Worst-case mục tiêu |
|---|---:|---:|
| HGDO | < 0.5 ms | < 1.5 ms |
| Lipschitz UIO | < 1.0 ms | < 2.5 ms |
| Comparator/quality | < 0.2 ms | < 0.5 ms |
| Toàn module nếu tuần tự | < 2 ms | < 4 ms |

Nếu chạy đa nhân trên companion computer, HGDO và UIO nên chạy hai thread riêng.

CPU headroom toàn hệ thống:

\[
\ge 40\%
\]

---

## 14. Kiến trúc phần mềm

```cpp
class AeroDisturbObserverCore {
public:
    ObserverBundle update(const StateSnapshot& state,
                          const DynaSenseOutput& context);

private:
    HighGainDisturbanceObserver hgdo;
    LipschitzUnknownInputObserver uio;
    ObserverHealthMonitor health;
    ObserverComparator comparator;
};
```

Nếu đa nhân:

```text
Thread A: HGDO
Thread B: UIO
Thread C: comparator/health
```

Dùng double buffering hoặc atomic latest-output.

---

## 15. Tiêu chí nghiệm thu

### Estimate quality

- RMSE disturbance.
- Bias steady-state.
- Gust rise time.
- Estimate noise RMS.
- Peak error.
- Saturation percentage.
- Observer disagreement.

### Closed-loop relevance

Observer tốt hơn phải giảm:

- Hover RMS position error.
- Moving velocity RMSE.
- Moving perpendicular velocity error.
- Detection-to-compensation latency.
- Control effort.

### Real-time

- Không deadline miss.
- Output age < 20 ms.
- Không NaN/Inf.
- Không peaking vượt physical limit.
- Không memory growth.

---

## 16. Giao diện với module tiếp theo

```cpp
struct ObserverEstimate {
    uint64_t timestamp;
    Vector2f disturbance_accel_xy;
    float quality;
    float execution_time_ms;
    bool valid;
};

struct ObserverBundle {
    ObserverEstimate hgdo;
    ObserverEstimate uio;
    float disagreement;
    bool bundle_valid;
};
```
