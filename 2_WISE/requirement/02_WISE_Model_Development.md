# WISE — Giai đoạn 2: Xây dựng HGDO và Lipschitz UIO

## 1. Mục tiêu

Giai đoạn này triển khai hoàn chỉnh:

> **WISE — Wind Inference via State Estimation**

WISE phải chạy hai observer độc lập trên cùng dữ liệu:

```text
HGDO
Lipschitz UIO
```

Cả hai xuất:

\[
\hat{\mathbf d}_{xy}
\quad [m/s^2]
\]

Mục tiêu triển khai:

- Clean code.
- Giao diện thống nhất.
- Có thể chạy song song.
- Không cấp phát động trong vòng real-time.
- Không giải LMI online.
- Có validity, quality và timing.
- Dễ A/B test.
- Không tự động fusion trước khi hoàn tất kiểm chứng.

---

# 2. Chính sách ghi đè

Không tạo:

```text
hgdo_model_v1
hgdo_model_v2
uio_new
uio_best
wise_final
```

Chỉ sử dụng:

```text
artifacts/current/
```

Quy trình build:

1. Build vào `artifacts/current.tmp/`.
2. Chạy unit test.
3. Chạy log replay.
4. Chạy parity test.
5. Chạy runtime benchmark.
6. Chỉ khi PASS mới atomic replace `artifacts/current/`.

---

# 3. Cấu trúc phần mềm

```text
wise/
├── src/
│   └── wise/
│       ├── interfaces/
│       │   ├── wise_input.py
│       │   ├── observer_output.py
│       │   └── health_output.py
│       │
│       ├── dynamics/
│       │   ├── frame_transform.py
│       │   ├── thrust_model.py
│       │   └── nominal_acceleration.py
│       │
│       ├── hgdo/
│       │   ├── hgdo_config.py
│       │   ├── hgdo_state.py
│       │   └── hgdo_observer.py
│       │
│       ├── uio/
│       │   ├── uio_config.py
│       │   ├── uio_state.py
│       │   └── lipschitz_uio.py
│       │
│       ├── health/
│       │   ├── validity.py
│       │   ├── quality.py
│       │   └── disagreement.py
│       │
│       └── runtime/
│           └── wise_engine.py
│
├── cpp/
│   ├── include/wise/
│   └── src/
│
├── tests/
│   ├── unit/
│   ├── integration/
│   ├── parity/
│   └── runtime/
│
└── scripts/
    ├── build_wise.py
    ├── export_wise.py
    └── replay_wise.py
```

Không chia thêm module cấp hệ thống. Các thư mục trên chỉ là component nội bộ của WISE.

---

# 4. Chuẩn clean code

## 4.1. Interface thống nhất

```python
@dataclass(frozen=True)
class WiseInput:
    timestamp_ns: int
    vx: float
    vy: float
    roll: float
    pitch: float
    yaw: float
    thrust: float
    mode: str
    sage_residual_x: float
    sage_residual_y: float
    sage_data_quality: float
    estimator_valid: bool
    sample_is_new: bool
```

```python
@dataclass(frozen=True)
class ObserverOutput:
    timestamp_ns: int
    disturbance_x: float
    disturbance_y: float
    quality: float
    execution_time_ms: float
    valid: bool
    saturated: bool
    stale: bool
```

## 4.2. Common observer interface

```python
class DisturbanceObserver(Protocol):
    def reset(self, initial_input: WiseInput) -> None:
        ...

    def update(self, sample: WiseInput) -> ObserverOutput:
        ...
```

## 4.3. Quy tắc

- Không global mutable state.
- Không hard-code gain.
- Không file I/O trong `update()`.
- Không log blocking.
- Không exception thoát ra khỏi control loop.
- Không trộn frame trong class observer.
- Không để HGDO gọi UIO hoặc ngược lại.
- Health monitor độc lập với observer core.

---

# 5. Step 1 — Xây dựng lớp dữ liệu và validation

## Việc cần làm

- Implement `WiseInput`.
- Implement `ObserverOutput`.
- Implement config schema.
- Validate unit/frame.
- Validate timestamp.
- Validate finite values.

## Phải đạt

```text
input invalid → observer không update correction
input stale → output stale=true
NaN/Inf → valid=false
duplicate velocity sample → không measurement correction lặp
```

### Trạng thái tiến độ

- [ ] Dataclass/interface hoàn tất.
- [ ] Schema validation hoàn tất.
- [ ] Timestamp guard hoàn tất.
- [ ] NaN/Inf guard hoàn tất.
- [ ] Duplicate sample guard hoàn tất.

---

# 6. Step 2 — Xây dựng Nominal Dynamics Provider

## 6.1. API

```python
class NominalDynamicsProvider:
    def acceleration_xy(self, sample: WiseInput) -> Vector2:
        ...
```

## 6.2. Công thức

\[
\mathbf a_{nom,xy}
=
\Pi_{xy}
\left(
\frac{T}{m}
R_{I\leftarrow B}
\mathbf e_3
\right)
+
\mathbf a_{drag,model}
\]

## 6.3. Yêu cầu

- Một nơi duy nhất tính nominal acceleration.
- HGDO và UIO dùng cùng output.
- Không copy công thức vào hai observer.
- Có thrust delay model nếu cần.
- Có saturation flag.
- Có unit test theo góc chuẩn.

### Trạng thái tiến độ

- [ ] Frame transform hoàn tất.
- [ ] Thrust model hoàn tất.
- [ ] Nominal acceleration hoàn tất.
- [ ] HGDO/UIO dùng chung provider.
- [ ] Unit tests đạt.

---

# 7. Step 3 — Xây dựng HGDO state

## State tối thiểu

\[
\hat{\mathbf v}
=
\begin{bmatrix}
\hat v_x\\
\hat v_y
\end{bmatrix}
\]

\[
\hat{\mathbf d}
=
\begin{bmatrix}
\hat d_x\\
\hat d_y
\end{bmatrix}
\]

Class:

```python
@dataclass
class HgdoState:
    velocity_hat: Vector2
    disturbance_hat: Vector2
    initialized: bool
```

## Reset

Khi reset:

\[
\hat{\mathbf v}_0=\mathbf v_0
\]

\[
\hat{\mathbf d}_0=\mathbf 0
\]

Không reset khi chuyển Hover/Moving thông thường.

Reset khi:

- Estimator hard reset.
- Timestamp jump lớn.
- Disarmed lâu.
- Configuration changed.
- State corruption.

### Trạng thái tiến độ

- [ ] State class hoàn tất.
- [ ] Reset rules hoàn tất.
- [ ] Mode transition không reset.
- [ ] Hard reset test đạt.

---

# 8. Step 4 — Xây dựng HGDO continuous update

Dạng vector:

\[
\dot{\hat{\mathbf v}}
=
\mathbf a_{nom}
+
\hat{\mathbf d}
+
\frac{\alpha_1}{\epsilon}
\operatorname{sat}_{e}
(\mathbf v-\hat{\mathbf v})
\]

\[
\dot{\hat{\mathbf d}}
=
\frac{\alpha_2}{\epsilon^2}
\operatorname{sat}_{e}
(\mathbf v-\hat{\mathbf v})
\]

Trong đó:

\[
\operatorname{sat}_{e}
\]

giới hạn innovation/correction.

## Yêu cầu

- Gain matrix có thể dùng scalar chung hoặc gain riêng trục.
- Polynomial phải Hurwitz.
- Không dùng derivative đo trực tiếp.
- Có deadband tùy chọn nhỏ hơn noise floor.
- Có correction limit.

### Trạng thái tiến độ

- [ ] Differential equations hoàn tất.
- [ ] Gain load từ config.
- [ ] Correction saturation hoàn tất.
- [ ] Deadband tùy chọn hoàn tất.
- [ ] Dimension tests đạt.

---

# 9. Step 5 — Rời rạc hóa HGDO

## 9.1. Bản đầu

Dùng Euler bán tường minh hoặc RK2.

Ví dụ Euler:

\[
\hat{\mathbf v}_{k+1}
=
\hat{\mathbf v}_k
+
T_s
\dot{\hat{\mathbf v}}_k
\]

\[
\hat{\mathbf d}_{k+1}
=
\hat{\mathbf d}_k
+
T_s
\dot{\hat{\mathbf d}}_k
\]

## 9.2. Quy tắc

- Không đổi \(T_s\) runtime mà không thiết kế lại.
- Nếu timing jitter nhỏ, dùng \(T_s\) danh định.
- Nếu jitter đáng kể, có thể dùng measured \(\Delta t\) bị clamp.
- Clamp:

```text
dt_min <= dt <= dt_max
```

## 9.3. So sánh integrator

Benchmark:

- Euler.
- RK2.

Chọn RK2 nếu cải thiện đáng kể mà runtime vẫn đạt.

### Trạng thái tiến độ

- [ ] Integrator hoàn tất.
- [ ] dt clamp hoàn tất.
- [ ] Euler/RK2 benchmark hoàn tất.
- [ ] 100 Hz stability test đạt.

---

# 10. Step 6 — Bảo vệ HGDO

Pipeline:

```text
innovation
→ innovation saturation
→ state update
→ disturbance saturation
→ disturbance rate limit
→ startup ramp
→ validity check
```

## Peaking flag

Bật khi:

```text
raw disturbance > output limit
innovation saturation liên tục
rate limiter hoạt động liên tục
```

## Quality HGDO

Ví dụ:

\[
q_H
=
q_{input}
q_{age}
q_{sat}
q_{innovation}
\]

Output quality phải nằm:

\[
q_H\in[0,1]
\]

### Trạng thái tiến độ

- [ ] Peaking flag hoàn tất.
- [ ] Output saturation hoàn tất.
- [ ] Rate limiter hoàn tất.
- [ ] Startup ramp hoàn tất.
- [ ] Quality metric hoàn tất.

---

# 11. Step 7 — Xây dựng UIO state và matrices

Augmented state:

\[
\hat{\mathbf z}
=
\begin{bmatrix}
\hat v_x&
\hat v_y&
\hat d_x&
\hat d_y
\end{bmatrix}^T
\]

Load matrices:

```text
A_a
B_a
C_a
L
```

## Yêu cầu

- Fixed-size matrices.
- Dimension compile-time nếu C++.
- Matrix checksum.
- Không load lại mỗi cycle.
- Condition-number check lúc startup.

### Trạng thái tiến độ

- [ ] UIO state class hoàn tất.
- [ ] Matrix loader hoàn tất.
- [ ] Dimension check hoàn tất.
- [ ] Checksum hoàn tất.
- [ ] Condition-number warning hoàn tất.

---

# 12. Step 8 — Xây dựng nonlinear function UIO

API:

```python
class LipschitzNonlinearity:
    def evaluate(self, z_hat, control) -> Vector:
        ...
```

## Yêu cầu

- Cùng phương trình với lúc thiết kế LMI.
- Không thêm nonlinear term runtime mà LMI chưa bao phủ.
- Có domain check.
- Có bounded output.
- Có numerical test.

### Trạng thái tiến độ

- [ ] Nonlinear function hoàn tất.
- [ ] Jacobian test hoàn tất.
- [ ] Domain limits hoàn tất.
- [ ] Lipschitz bound consistency test đạt.

---

# 13. Step 9 — Xây dựng UIO update

\[
\dot{\hat{\mathbf z}}
=
A_a\hat{\mathbf z}
+
B_a\mathbf u
+
\Phi_a(\hat{\mathbf z},\mathbf u)
+
L(\mathbf y-C_a\hat{\mathbf z})
\]

Rời rạc hóa:

\[
\hat{\mathbf z}_{k+1}
=
\hat{\mathbf z}_k
+
T_s\dot{\hat{\mathbf z}}_k
\]

hoặc dùng exact/Runge–Kutta nếu cần.

## Output

\[
\hat{\mathbf d}_{UIO}
=
\begin{bmatrix}
\hat z_3\\
\hat z_4
\end{bmatrix}
\]

## Yêu cầu

- Không numerical derivative của velocity nếu không cần.
- Innovation saturation chỉ dùng nếu theorem và test cho phép.
- Output saturation sau reconstruction.
- Không giải LMI online.

### Trạng thái tiến độ

- [ ] UIO differential update hoàn tất.
- [ ] Discrete update hoàn tất.
- [ ] Output extraction hoàn tất.
- [ ] Saturation hoàn tất.
- [ ] 100 Hz replay đạt.

---

# 14. Step 10 — UIO domain và health monitor

UIO valid khi:

```text
input trong Lipschitz domain
matrix artifact valid
timestamp valid
state finite
innovation finite
disturbance within physical range
```

Quality UIO:

\[
q_U
=
q_{input}
q_{domain}
q_{innovation}
q_{age}
q_{model}
\]

Model-domain flag phải giảm quality trước khi output bị loại hoàn toàn.

### Trạng thái tiến độ

- [ ] Domain monitor hoàn tất.
- [ ] Innovation monitor hoàn tất.
- [ ] Quality metric hoàn tất.
- [ ] Invalid-state recovery hoàn tất.

---

# 15. Step 11 — Xây dựng observer disagreement

\[
e_{HU}
=
\|
\hat{\mathbf d}_{HGDO}
-
\hat{\mathbf d}_{UIO}
\|_2
\]

Class:

```python
class ObserverDisagreementMonitor:
    def update(self, hgdo, uio) -> float:
        ...
```

## Yêu cầu

- Chỉ tính khi cả hai valid.
- Có low-latency smoothing tùy chọn.
- Không fusion tự động.
- Log theo mode.
- Có threshold cảnh báo.

### Trạng thái tiến độ

- [ ] Disagreement metric hoàn tất.
- [ ] Validity guard hoàn tất.
- [ ] Threshold hoàn tất.
- [ ] Event logging hoàn tất.

---

# 16. Step 12 — Xây dựng WiseEngine

```python
class WiseEngine:
    def update(self, sample: WiseInput) -> WiseOutput:
        input_health = self.input_validator.evaluate(sample)

        nominal_accel = self.dynamics.acceleration_xy(sample)

        hgdo_output = self.hgdo.update(
            sample,
            nominal_accel,
            input_health
        )

        uio_output = self.uio.update(
            sample,
            nominal_accel,
            input_health
        )

        disagreement = self.disagreement.update(
            hgdo_output,
            uio_output
        )

        return WiseOutput(
            hgdo=hgdo_output,
            uio=uio_output,
            disagreement=disagreement,
        )
```

## Yêu cầu

- HGDO và UIO nhận cùng snapshot.
- Thời điểm bắt đầu/kết thúc được đo riêng.
- Một observer lỗi không làm observer kia dừng.
- Exception nội phải chuyển thành invalid output.
- Không chọn winner trong `WiseEngine`.

### Trạng thái tiến độ

- [ ] WiseEngine hoàn tất.
- [ ] Independent failure test đạt.
- [ ] Shared snapshot test đạt.
- [ ] Timing measurement hoàn tất.

---

# 17. Step 13 — Triển khai song song

## Companion computer đa nhân

```text
Thread A: input snapshot + nominal dynamics
Thread B: HGDO
Thread C: UIO
Thread D: health/disagreement/output
```

## Quy tắc

- Dùng double buffering.
- Mỗi output có timestamp.
- Không mutex dài.
- Không observer đọc snapshot đang ghi.
- Có thread heartbeat.
- Có CPU affinity nếu cần.
- Logging thread riêng.

## Flight controller một lõi

- Không gọi là multicore.
- Có thể chạy tuần tự 100 Hz.
- Hoặc work queue riêng nhưng vẫn cùng CPU.
- Đo WCET toàn hệ thống.

### Trạng thái tiến độ

- [ ] Double buffer hoàn tất.
- [ ] Atomic output hoàn tất.
- [ ] Thread heartbeat hoàn tất.
- [ ] No blocking logging.
- [ ] Race-condition tests đạt.

---

# 18. Step 14 — Export C/C++

Artifact:

```text
artifacts/current/
├── hgdo/
│   ├── config.bin
│   └── metadata.json
├── uio/
│   ├── matrices.bin
│   ├── domain.json
│   └── metadata.json
└── metadata/
    ├── git_commit.txt
    ├── config_hash.txt
    ├── sage_artifact_hash.txt
    └── checksum.txt
```

## Yêu cầu

- Python/C++ parity.
- Float32 test.
- Endianness rõ.
- Fixed dimensions.
- Atomic overwrite.
- Artifact corruption detection.

### Trạng thái tiến độ

- [ ] Export schema hoàn tất.
- [ ] C++ loader hoàn tất.
- [ ] Parity test đạt.
- [ ] Corruption test đạt.
- [ ] Atomic overwrite đạt.

---

# 19. Step 15 — Unit tests bắt buộc

## HGDO

- Reset.
- Zero disturbance.
- Constant disturbance.
- Step disturbance.
- Noise.
- Peaking.
- Stale input.
- Duplicate sample.
- Saturation.

## UIO

- Matrix dimensions.
- LMI gain load.
- Zero disturbance.
- Constant disturbance.
- Nonlinear domain edge.
- Out-of-domain.
- Stale input.
- Matrix corruption.
- Divergence recovery.

## Shared

- Same units.
- Same frame.
- Same timestamp.
- Independent failure.
- Disagreement.

### Phải đạt

```text
required tests pass = 100%
line coverage >= 90%
branch coverage >= 85%
```

---

# 20. Runtime budget

Tại 100 Hz:

| Thành phần | Average | P99 | Worst-case |
|---|---:|---:|---:|
| Nominal dynamics | <0.2 ms | <0.4 ms | <0.6 ms |
| HGDO | <0.5 ms | <1.0 ms | <1.5 ms |
| UIO | <1.0 ms | <2.0 ms | <2.5 ms |
| Health/disagreement | <0.2 ms | <0.4 ms | <0.5 ms |
| Toàn WISE tuần tự | <2.0 ms | <3.5 ms | <4.0 ms |

Yêu cầu:

```text
deadline miss = 0
memory growth = 0
CPU headroom toàn hệ thống >= 40%
```

---

# 21. Checklist hoàn tất giai đoạn

- [ ] Interfaces hoàn tất.
- [ ] Nominal dynamics provider hoàn tất.
- [ ] HGDO state/update hoàn tất.
- [ ] HGDO protection hoàn tất.
- [ ] UIO matrices/state hoàn tất.
- [ ] UIO nonlinear function hoàn tất.
- [ ] UIO update hoàn tất.
- [ ] UIO domain monitor hoàn tất.
- [ ] Quality metrics hoàn tất.
- [ ] Disagreement monitor hoàn tất.
- [ ] WiseEngine hoàn tất.
- [ ] Parallel runtime hoàn tất.
- [ ] Unit tests đạt.
- [ ] Integration tests đạt.
- [ ] Python/C++ parity đạt.
- [ ] Runtime budget đạt.
- [ ] Artifacts được ghi đè atomic.
- [ ] Không tạo phiên bản nhỏ.

---

# 22. Lệnh build chuẩn

```bash
python scripts/build_wise.py \
    --config config/current \
    --calibration calibration/current \
    --output-temp artifacts/current.tmp \
    --run-tests \
    --overwrite-current-on-pass
```

---

# 23. Definition of Done

> WISE được xây dựng hoàn tất khi HGDO và Lipschitz UIO chạy độc lập trên cùng snapshot 100 Hz, cùng xuất gia tốc disturbance theo cùng frame; mỗi observer có validity và quality riêng; một observer lỗi không ảnh hưởng observer kia; Python/C++ tương đương; runtime không deadline miss; và `artifacts/current/` chỉ được ghi đè sau khi toàn bộ test PASS.
