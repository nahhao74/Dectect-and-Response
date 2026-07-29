# WISE — Giai đoạn 3: Kiểm chứng, So sánh và Chọn HGDO hoặc Lipschitz UIO

## 1. Mục tiêu

Giai đoạn này xác định observer nào phù hợp hơn cho pipeline:

1. **HGDO**
2. **Lipschitz UIO**

Không chọn observer chỉ dựa trên một đồ thị hoặc một RMSE duy nhất.

Observer được chọn phải:

- Đạt tất cả cổng an toàn.
- Đạt deadline real-time.
- Ước lượng disturbance đủ chính xác.
- Có latency thấp.
- Không khuếch đại noise quá mức.
- Cải thiện Hover và Moving khi đưa vào AEGIS.
- Robust với model mismatch.
- Không tạo peaking nguy hiểm.
- Có kết quả lặp lại qua nhiều flight.

Có thể xảy ra ba kết quả hợp lệ:

```text
HGDO thắng toàn bộ
UIO thắng toàn bộ
Chọn theo mode: HGDO cho một mode, UIO cho mode còn lại
```

Nếu khác biệt không có ý nghĩa:

```text
chọn observer đơn giản hơn và có WCET thấp hơn
```

---

# 2. Chính sách báo cáo và ghi đè

Không tạo:

```text
comparison_v1
comparison_final
winner_latest
selected_observer_v2
```

Chỉ sử dụng:

```text
reports/current/
selection/current/
```

Quy trình:

1. Chạy toàn bộ evaluation vào thư mục tạm.
2. Kiểm tra đủ scenario.
3. Kiểm tra statistical confidence.
4. Sinh acceptance report.
5. Chỉ khi PASS mới ghi đè `reports/current/`.
6. Chỉ khi có quyết định hợp lệ mới ghi đè:

```text
selection/current/selected_observer.yaml
```

---

# 3. Cấu trúc thư mục

```text
wise/
├── evaluation/
│   ├── ground_truth.py
│   ├── estimation_metrics.py
│   ├── latency_metrics.py
│   ├── runtime_metrics.py
│   ├── robustness_metrics.py
│   ├── closed_loop_metrics.py
│   ├── statistical_comparison.py
│   └── observer_selection.py
│
├── reports/
│   └── current/
│       ├── hgdo_report.md
│       ├── uio_report.md
│       ├── comparison_report.md
│       ├── runtime_report.md
│       ├── closed_loop_report.md
│       └── acceptance_report.md
│
├── selection/
│   └── current/
│       └── selected_observer.yaml
│
├── tests/
│   ├── simulation/
│   ├── replay/
│   ├── sitl/
│   ├── hil/
│   └── flight/
│
└── scripts/
    ├── evaluate_wise.py
    ├── compare_observers.py
    └── select_observer.py
```

---

# 4. Nguyên tắc so sánh công bằng

HGDO và UIO phải dùng:

```text
cùng input
cùng timestamp
cùng sampling rate
cùng disturbance unit
cùng physical output limit
cùng test scenario
cùng AEGIS compensation limits
cùng PX4 gains
cùng payload
cùng battery range
```

Không được:

- Tune HGDO trên test set rồi giữ UIO chưa tune.
- Chạy HGDO 200 Hz và UIO 50 Hz trong so sánh chính.
- Dùng filter khác nhau mà không báo cáo latency.
- Bỏ các flight xấu chỉ cho một observer.

So sánh chính:

\[
f_{HGDO}=f_{UIO}=100\text{ Hz}
\]

Benchmark 200 Hz của HGDO là thử nghiệm phụ.

---

# 5. Step 1 — Xác định ground truth

## 5.1. Simulation/SITL

Ưu tiên đầu tiên vì có disturbance truth chính xác:

```text
dx_true
dy_true
```

Scenario:

- Step disturbance.
- Ramp disturbance.
- Sinusoidal disturbance.
- Gust pulse.
- Direction change.
- Colored noise disturbance.

## 5.2. Thử nghiệm có kiểm soát

Các lựa chọn:

1. Fan field được đo bằng anemometer và mô hình drag đã hiệu chuẩn.
2. Tether/load-cell measurement.
3. Motion-capture + thrust model + smoothed acceleration reconstruction.
4. External force sensor trong bench setup.

## 5.3. Flight ngoài trời

Thường không có ground truth tuyệt đối.

Khi đó đánh giá bằng:

- Consistency.
- Cross-observer agreement.
- Closed-loop improvement.
- Residual after compensation.
- Position/velocity tracking metrics.

## Yêu cầu

Không gọi estimate từ EKF2 là ground truth tuyệt đối.

### Trạng thái tiến độ

- [ ] Simulation truth hoàn tất.
- [ ] Controlled-test reference hoàn tất.
- [ ] Ground-truth uncertainty được ghi.
- [ ] Outdoor evaluation không tuyên bố RMSE tuyệt đối nếu không có truth.

---

# 6. Step 2 — Xây dựng bộ scenario

## 6.1. Hover

```text
no disturbance
constant weak disturbance
constant medium disturbance
constant strong disturbance
step gust
short pulse gust
ramp wind
direction change
```

## 6.2. Moving tức thời

```text
constant command + no wind
constant command + headwind
constant command + tailwind
constant command + crosswind
step command + no wind
step command + gust
direction reversal + wind
stop-to-hover + persistent wind
```

## 6.3. Model mismatch

```text
mass +10%
mass -10%
thrust map error
drag mismatch
sensor bias
timestamp delay
```

## 6.4. Data quality

```text
1% missing samples
5% missing samples
timestamp jitter
single outlier
estimator reset
stale measurement
```

### Phải đạt

- [ ] Tất cả scenario bắt buộc tồn tại.
- [ ] Mỗi scenario có tối thiểu 5 lần lặp flight/seed.
- [ ] Có test chưa dùng khi tuning.
- [ ] Scenario metadata đầy đủ.

---

# 7. Step 3 — Kiểm tra artifact và parity

Trước so sánh:

- Checksum.
- Matrix dimensions.
- Config hash.
- Python/C++ parity.
- Same output units.
- Same timestamp convention.

### Phải đạt

```text
artifact integrity = 100%
Python/C++ samples within tolerance = 100%
```

### Trạng thái tiến độ

- [ ] HGDO artifact đạt.
- [ ] UIO artifact đạt.
- [ ] Parity đạt.
- [ ] Config frozen.

---

# 8. Step 4 — Kiểm tra zero-disturbance

Mục tiêu:

\[
\hat{\mathbf d}\approx0
\]

Metrics:

- Bias.
- Noise RMS.
- Peak.
- 95th percentile.
- False nonzero duration.
- Saturation count.

## Cổng bắt buộc

```text
no NaN/Inf
no divergence
no sustained saturation
bias nằm trong ngưỡng dự án
noise không kích hoạt AEGIS nguy hiểm
```

### Trạng thái tiến độ

- [ ] Hover nominal đạt.
- [ ] Moving nominal đạt.
- [ ] Command transient nominal đạt.
- [ ] Startup peaking được đo.

---

# 9. Step 5 — Kiểm tra constant disturbance

Metrics:

\[
RMSE
=
\sqrt{
\frac{1}{N}
\sum_k
\|
\mathbf d_k-\hat{\mathbf d}_k
\|^2
}
\]

Thêm:

- MAE.
- Bias.
- Settling time.
- Overshoot.
- Steady-state error.
- Direction error.

Direction error:

\[
e_\theta
=
\operatorname{wrap}
\left(
\operatorname{atan2}(\hat d_y,\hat d_x)
-
\operatorname{atan2}(d_y,d_x)
\right)
\]

### Trạng thái tiến độ

- [ ] Weak disturbance đạt.
- [ ] Medium disturbance đạt.
- [ ] Strong disturbance đạt.
- [ ] Direction accuracy được báo cáo.

---

# 10. Step 6 — Kiểm tra gust và time-varying disturbance

Metrics:

- Onset detection-to-estimate delay.
- Rise time.
- Peak error.
- Phase lag.
- Decay time.
- Direction-change delay.

## Định nghĩa latency

Chọn threshold:

\[
\|\hat{\mathbf d}\|
\ge
\rho
\|\mathbf d_{true}\|
\]

Ví dụ:

\[
\rho=0.5
\]

Latency:

\[
T_{latency}
=
t_{\hat d,\rho}
-
t_{d,onset}
\]

Dùng cùng \(\rho\) cho hai observer.

### Trạng thái tiến độ

- [ ] Step gust latency đo xong.
- [ ] Pulse gust đo xong.
- [ ] Ramp đo xong.
- [ ] Direction change đo xong.
- [ ] Phase lag được báo cáo.

---

# 11. Step 7 — Kiểm tra peaking và noise amplification

## HGDO

Đo:

- Startup peak.
- Peak sau outlier.
- Correction saturation time.
- Rate-limit activation.
- Noise gain.

## UIO

Đo:

- Startup transient.
- Innovation spike.
- Domain-exit behavior.
- State divergence.

## Cổng bắt buộc

```text
output không vượt physical safety limit
không giữ saturation kéo dài
startup ramp hoạt động
single outlier không tạo estimate nguy hiểm
```

### Trạng thái tiến độ

- [ ] HGDO peaking report hoàn tất.
- [ ] UIO transient report hoàn tất.
- [ ] Noise sweep hoàn tất.
- [ ] Outlier test đạt.

---

# 12. Step 8 — Kiểm tra robustness với model mismatch

Thay đổi từng tham số:

```text
mass
thrust gain
thrust delay
drag
sensor bias
```

Metrics:

- RMSE degradation.
- Bias degradation.
- Latency degradation.
- Invalid rate.
- Closed-loop degradation.

Định nghĩa degradation:

\[
D_{RMSE}
=
\frac{RMSE_{mismatch}-RMSE_{nominal}}
{RMSE_{nominal}}
\]

### Phải đạt

Observer không được:

- Diverge.
- Output NaN.
- Saturate liên tục.
- Làm AEGIS mất ổn định.

### Trạng thái tiến độ

- [ ] Mass sweep hoàn tất.
- [ ] Thrust sweep hoàn tất.
- [ ] Drag sweep hoàn tất.
- [ ] Sensor bias sweep hoàn tất.
- [ ] Robustness ranking hoàn tất.

---

# 13. Step 9 — Kiểm tra missing data và timing

Scenario:

- Duplicate velocity sample.
- 1% missing.
- 5% missing.
- 10–20 ms jitter.
- Stale state.
- Timestamp jump.

Metrics:

- Invalid output rate.
- Recovery time.
- Estimate error.
- Deadline miss.
- False spike.

### Phải đạt

```text
duplicate sample không correction lặp
stale input → stale flag
recovery không peaking nguy hiểm
```

### Trạng thái tiến độ

- [ ] Duplicate test đạt.
- [ ] Missing 1% đạt.
- [ ] Missing 5% đạt.
- [ ] Jitter test đạt.
- [ ] Recovery test đạt.

---

# 14. Step 10 — Runtime benchmark

Tại:

\[
100\text{ Hz}
\]

Đo riêng:

```text
average
median
P95
P99
worst-case
jitter
memory
CPU usage
deadline misses
```

## Cổng bắt buộc

| Chỉ tiêu | HGDO | UIO |
|---|---:|---:|
| Average | <0.5 ms | <1.0 ms |
| P99 | <1.0 ms | <2.0 ms |
| Worst-case | <1.5 ms | <2.5 ms |
| Deadline miss | 0 | 0 |
| Memory growth | 0 | 0 |

Chạy soak test:

```text
>= 30 phút
```

### Trạng thái tiến độ

- [ ] Desktop benchmark.
- [ ] Target hardware benchmark.
- [ ] 30-minute soak.
- [ ] No deadline miss.
- [ ] CPU headroom đo xong.

---

# 15. Step 11 — Open-loop log replay

Chạy HGDO và UIO trên cùng flight logs, không bù.

Đánh giá:

- Output consistency.
- Observer disagreement.
- Correlation với SAGE residual.
- Reaction to wind events.
- Reaction to command transients.
- Invalid flags.

### Phải đạt

- Không crash.
- Không divergence.
- Không false spike nguy hiểm.
- Event timestamp đúng.

### Trạng thái tiến độ

- [ ] Hover logs hoàn tất.
- [ ] Moving logs hoàn tất.
- [ ] Wind logs hoàn tất.
- [ ] Edge-case logs hoàn tất.

---

# 16. Step 12 — SITL/HIL shadow mode

WISE chạy real-time nhưng AEGIS chưa dùng output để bù.

Kiểm tra:

- Timing.
- Thread safety.
- Timestamp age.
- Startup.
- Mode transitions.
- Data loss.
- Observer disagreement.

### Trạng thái tiến độ

- [ ] SITL shadow đạt.
- [ ] HIL/replay target đạt.
- [ ] No real-time fault.
- [ ] Health flags đúng.

---

# 17. Step 13 — Closed-loop A/B test với AEGIS

Cấu hình bắt buộc:

```text
Test A: compensation OFF
Test B: HGDO compensation
Test C: UIO compensation
```

Giữ cố định:

- PX4 gains.
- SAGE thresholds.
- AEGIS gains/limits.
- Payload.
- Command.
- Wind condition.
- Battery range.

## Hover metrics

- RMS position error.
- Peak position excursion.
- Settling time.
- Control effort.
- Saturation duration.

## Moving metrics

- Velocity RMSE.
- Error theo hướng command.
- Error vuông góc command.
- Rise time.
- Overshoot.
- Control effort.

### Cổng bắt buộc

Observer được chọn phải cải thiện so với compensation OFF mà không:

- Gây oscillation.
- Tăng saturation nguy hiểm.
- Tăng control effort quá mức.
- Làm xấu command transient nghiêm trọng.

### Trạng thái tiến độ

- [ ] Compensation OFF baseline.
- [ ] HGDO closed-loop tests.
- [ ] UIO closed-loop tests.
- [ ] Hover comparison.
- [ ] Moving comparison.
- [ ] Safety review.

---

# 18. Step 14 — Metrics chính để xếp hạng

## 18.1. Estimation metrics

```text
RMSE
MAE
bias
direction error
latency
noise RMS
peak error
```

## 18.2. Robustness metrics

```text
RMSE degradation
invalid rate
recovery time
out-of-domain behavior
```

## 18.3. Runtime metrics

```text
P99
WCET
CPU
memory
deadline misses
```

## 18.4. Closed-loop metrics

```text
Hover position RMS
Moving velocity RMSE
perpendicular command error
control effort
saturation time
```

---

# 19. Step 15 — Cổng an toàn bắt buộc

Observer bị loại nếu bất kỳ điều kiện nào xảy ra:

- NaN/Inf.
- Divergence.
- Deadline miss trong soak test.
- Output stale nhưng vẫn marked valid.
- Peaking vượt giới hạn an toàn.
- Sustained saturation.
- Closed-loop oscillation.
- Failsafe không hoạt động.
- Python/C++ parity fail.
- Out-of-domain UIO không được phát hiện.

Không dùng weighted score để cứu một observer đã fail cổng an toàn.

### Trạng thái tiến độ

- [ ] HGDO safety gates.
- [ ] UIO safety gates.
- [ ] Rejected scenarios được ghi.
- [ ] Không có gate bị bỏ qua.

---

# 20. Step 16 — Weighted comparison score

Chỉ tính cho observer đã PASS tất cả safety gates.

Chuẩn hóa từng metric:

\[
\tilde m_i
=
\frac{m_i-m_i^{best}}
{m_i^{worst}-m_i^{best}+\epsilon}
\]

Ví dụ score:

\[
S
=
0.20S_{RMSE}
+
0.15S_{latency}
+
0.10S_{noise}
+
0.10S_{robustness}
+
0.20S_{closed-loop}
+
0.10S_{peaking}
+
0.10S_{runtime}
+
0.05S_{invalid}
\]

Score thấp hơn tốt hơn.

Weights phải được khóa trước khi xem test set cuối.

### Trạng thái tiến độ

- [ ] Weights khóa trước final test.
- [ ] Metrics normalized.
- [ ] Score HGDO tính xong.
- [ ] Score UIO tính xong.
- [ ] Sensitivity với weights được kiểm tra.

---

# 21. Step 17 — Kiểm tra ý nghĩa thống kê

Dùng paired scenarios/repeated flights.

Báo cáo:

- Mean difference.
- Median difference.
- 95% confidence interval.
- Bootstrap confidence interval.
- Paired test phù hợp.
- Effect size.

Không tuyên bố thắng nếu chỉ chênh lệch rất nhỏ và không lặp lại.

## Quy tắc tuyên bố winner

Observer A thắng tổng thể khi:

1. Cả hai cùng PASS safety.
2. Score A thấp hơn ít nhất 10%.
3. Cải thiện primary closed-loop metric có 95% CI không chứa 0.
4. Không thua rõ rệt ở cả Hover lẫn Moving.
5. Kết quả lặp lại ở nhiều session.

Nếu không đạt:

```text
NO_CLEAR_WINNER
```

### Trạng thái tiến độ

- [ ] Repeated trials đủ.
- [ ] Confidence intervals hoàn tất.
- [ ] Effect size hoàn tất.
- [ ] Winner rule được áp dụng không thủ công.

---

# 22. Step 18 — Quy tắc chọn theo mode

Có thể chọn:

```text
HOVER: HGDO
MOVING: UIO
```

hoặc ngược lại, chỉ khi:

- Mỗi observer PASS safety trong mode tương ứng.
- Chênh lệch có ý nghĩa.
- Switching không gây discontinuity.
- AEGIS có soft transition.
- Observer vẫn chạy liên tục, không khởi động khi switch.

Nếu mode-specific gain không chứng minh lợi ích rõ:

```text
chọn một observer duy nhất
```

để giảm complexity.

---

# 23. Step 19 — Tie-breaker

Nếu hai observer tương đương về chất lượng:

Ưu tiên theo thứ tự:

1. Không có safety warning.
2. WCET thấp hơn.
3. CPU thấp hơn.
4. Ít phụ thuộc model hơn.
5. Tuning đơn giản hơn.
6. Dễ debug hơn.

Trong trường hợp hòa thực tế, HGDO thường là lựa chọn mặc định hợp lý hơn vì kiến trúc đơn giản hơn, nhưng quyết định phải dựa trên kết quả dự án.

---

# 24. Step 20 — Sinh file lựa chọn

`selection/current/selected_observer.yaml`:

```yaml
selection:
  strategy: single  # single hoặc mode_specific

  hover: HGDO
  moving: HGDO

decision:
  safety_pass: true
  score_hgdo: ...
  score_uio: ...
  improvement_percent: ...
  confidence_interval: [...]
  clear_winner: true

artifacts:
  wise_hash: ...
  sage_hash: ...
  config_hash: ...
  report_hash: ...
```

Chỉ ghi đè khi acceptance PASS.

---

# 25. Acceptance matrix

| Hạng mục | HGDO | UIO |
|---|---|---|
| Artifact integrity | PASS/FAIL | PASS/FAIL |
| Zero-disturbance | PASS/FAIL | PASS/FAIL |
| Constant disturbance | PASS/FAIL | PASS/FAIL |
| Gust/time-varying | PASS/FAIL | PASS/FAIL |
| Peaking/noise | PASS/FAIL | PASS/FAIL |
| Model mismatch | PASS/FAIL | PASS/FAIL |
| Missing data | PASS/FAIL | PASS/FAIL |
| Runtime | PASS/FAIL | PASS/FAIL |
| Replay | PASS/FAIL | PASS/FAIL |
| SITL/HIL shadow | PASS/FAIL | PASS/FAIL |
| Closed-loop Hover | PASS/FAIL | PASS/FAIL |
| Closed-loop Moving | PASS/FAIL | PASS/FAIL |
| Overall safety | PASS/FAIL | PASS/FAIL |

---

# 26. Báo cáo cuối cùng

Sinh:

```text
reports/current/acceptance_report.md
```

Phải có:

- Test configuration.
- Dataset/scenario hash.
- HGDO parameters.
- UIO parameters.
- Estimation metrics.
- Runtime metrics.
- Robustness metrics.
- Closed-loop metrics.
- Statistical comparison.
- Safety failures.
- Winner hoặc `NO_CLEAR_WINNER`.
- Known limitations.
- Decision rationale.

---

# 27. Lệnh đánh giá chuẩn

```bash
python scripts/evaluate_wise.py \
    --wise-artifacts artifacts/current \
    --sage-artifacts ../sage/artifacts/current \
    --scenarios tests \
    --output-temp reports/current.tmp \
    --full
```

Chọn observer:

```bash
python scripts/select_observer.py \
    --report reports/current.tmp \
    --selection-temp selection/current.tmp \
    --overwrite-current-on-pass
```

---

# 28. Checklist hoàn tất giai đoạn

- [ ] Ground truth strategy hoàn tất.
- [ ] Scenario matrix hoàn tất.
- [ ] Artifact/parity đạt.
- [ ] Zero-disturbance test đạt.
- [ ] Constant-disturbance test đạt.
- [ ] Gust/time-varying test đạt.
- [ ] Peaking/noise test đạt.
- [ ] Model mismatch test đạt.
- [ ] Missing/timing test đạt.
- [ ] Runtime test đạt.
- [ ] Replay đạt.
- [ ] SITL/HIL shadow đạt.
- [ ] Closed-loop baseline đạt.
- [ ] HGDO closed-loop đạt.
- [ ] UIO closed-loop đạt.
- [ ] Safety gates áp dụng.
- [ ] Weighted score hoàn tất.
- [ ] Statistical comparison hoàn tất.
- [ ] Winner rule áp dụng.
- [ ] Selection file ghi đè atomic.
- [ ] Không tạo phiên bản nhỏ.

---

# 29. Definition of Done

> Giai đoạn kiểm chứng WISE hoàn tất khi HGDO và Lipschitz UIO đã được đánh giá trên cùng dữ liệu, cùng 100 Hz, cùng giới hạn và cùng AEGIS; mọi safety gate đã được áp dụng; kết quả có lặp lại và có khoảng tin cậy; observer được chọn cải thiện closed-loop thực tế; và `selected_observer.yaml` chỉ được ghi đè sau khi acceptance PASS. Nếu không có khác biệt đủ rõ, kết quả chính thức phải là `NO_CLEAR_WINNER`, không được lựa chọn bằng cảm tính.
