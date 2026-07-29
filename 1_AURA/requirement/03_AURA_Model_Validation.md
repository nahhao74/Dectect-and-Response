# AURA — Giai đoạn 3: Kiểm tra Chất lượng, Xác minh và Nghiệm thu

## 1. Mục tiêu

Giai đoạn này xác minh AURA trước khi kết nối với WISE và AEGIS.

AURA chỉ được nghiệm thu khi chứng minh được:

1. Predictor VARX–CELU đủ chính xác.
2. Residual nominal ổn định.
3. Detector phát hiện đúng disturbance.
4. Detector không nhầm command transient thành wind quá mức.
5. Module chạy real-time.
6. Output ổn định và an toàn.
7. Kết quả Python và runtime C/C++ tương đương.
8. Model artifact có thể ghi đè an toàn.

---

# 2. Nguyên tắc kiểm tra

Không đánh giá bằng một metric duy nhất.

Phải kiểm tra theo năm nhóm:

1. **Predictor quality**
2. **Residual quality**
3. **Detector quality**
4. **Runtime quality**
5. **Robustness and safety**

Không dùng validation set để báo cáo kết quả cuối.

Test set phải hoàn toàn độc lập theo flight/session.

---

# 3. Chính sách phiên bản

Kết quả kiểm tra hiện tại nằm tại:

```text
reports/current/
```

Mỗi lần đánh giá:

1. Xóa report tạm cũ.
2. Chạy toàn bộ test suite.
3. Sinh report mới.
4. Chỉ ghi đè `reports/current/` khi test hoàn tất.
5. Không tạo `report_v1`, `report_final_2`.

Artifact production chỉ ghi đè khi:

```text
ALL_REQUIRED_GATES = PASS
```

---

# 4. Cấu trúc thư mục

```text
aura/
├── evaluation/
│   ├── predictor_metrics.py
│   ├── residual_metrics.py
│   ├── detector_metrics.py
│   ├── runtime_benchmark.py
│   ├── robustness_tests.py
│   └── acceptance.py
│
├── tests/
│   ├── unit/
│   ├── integration/
│   ├── regression/
│   ├── runtime/
│   └── hardware_in_loop/
│
├── reports/
│   └── current/
│       ├── predictor_report.md
│       ├── residual_report.md
│       ├── detector_report.md
│       ├── runtime_report.md
│       ├── robustness_report.md
│       └── acceptance_report.md
│
└── scripts/
    ├── evaluate_aura.py
    ├── benchmark_aura.py
    └── accept_aura.py
```

---

# 5. Step 1 — Kiểm tra tính toàn vẹn artifact

## Kiểm tra

- Đủ file.
- Checksum đúng.
- Dataset manifest hash đúng.
- Config hash đúng.
- Normalization đúng kích thước.
- Matrix dimensions đúng.
- Threshold tồn tại.
- Không NaN/Inf.

### Phải đạt

```text
100% artifact integrity
```

### Trạng thái tiến độ

- [ ] Checksum đạt.
- [ ] Manifest match.
- [ ] Dimension check đạt.
- [ ] Config schema đạt.
- [ ] Không NaN/Inf.

---

# 6. Step 2 — Unit tests

## Các class cần test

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
ModelDomainGate
AuraEngine
```

## Trường hợp bắt buộc

- Input bình thường.
- Zero input.
- Max allowed input.
- Invalid timestamp.
- Duplicate sample.
- Missing sample.
- NaN/Inf.
- Mode transition.
- Detector reset.
- Detector freeze.
- Saturation.

### Phải đạt

```text
100% required unit tests pass
```

Coverage khuyến nghị:

```text
line coverage >= 90%
branch coverage >= 85%
```

### Trạng thái tiến độ

- [ ] Unit tests hoàn tất.
- [ ] Coverage đạt.
- [ ] Không flaky test.
- [ ] Không test phụ thuộc thứ tự chạy.

---

# 7. Step 3 — Kiểm tra Predictor VARX

## 7.1. Metrics

\[
RMSE_x
=
\sqrt{
\frac{1}{N}
\sum_k(v_{x,k}-\hat v_{x,k})^2
}
\]

\[
RMSE_y
=
\sqrt{
\frac{1}{N}
\sum_k(v_{y,k}-\hat v_{y,k})^2
}
\]

Thêm:

- MAE.
- Bias.
- \(R^2\).
- Peak error.
- 95th percentile error.
- One-step prediction.
- Multi-step free-run.

## 7.2. Tách theo mode

Báo cáo riêng:

```text
Hover
Moving steady command
Moving command transient
Mode transition
```

## 7.3. Tiêu chí

Không đặt ngưỡng tuyệt đối chung trước khi biết scale UAV.

Dùng baseline:

```text
VARX phải tốt hơn zero-order hold
VARX phải tốt hơn command-only baseline
```

Ngưỡng ban đầu khuyến nghị:

```text
validation RMSE không lớn hơn train RMSE quá 20%
test RMSE không lớn hơn validation RMSE quá 20%
bias nhỏ hơn 10% dải vận tốc vận hành
```

### Trạng thái tiến độ

- [ ] Baseline comparison đạt.
- [ ] Hover metrics đạt.
- [ ] Moving metrics đạt.
- [ ] Free-run ổn định.
- [ ] Không overfit rõ.

---

# 8. Step 4 — Kiểm tra hiệu quả CELU/Sigmoid

So sánh:

```text
VARX-only
VARX–CELU
```

## Phải chứng minh

- RMSE test giảm.
- Peak error không tăng.
- Residual bias không tăng.
- Residual autocorrelation không xấu hơn.
- Runtime vẫn đạt.
- Không có out-of-domain spike.

## Tiêu chí khuyến nghị

CELU chỉ được giữ nếu:

```text
test RMSE cải thiện ít nhất 5%
hoặc cải thiện rõ ở vùng phi tuyến quan trọng
```

và:

```text
worst-case error không tăng quá 10%
runtime không vượt budget
```

Nếu không đạt:

```text
fallback sang VARX-only
```

### Trạng thái tiến độ

- [ ] A/B test hoàn tất.
- [ ] RMSE cải thiện.
- [ ] Peak error không xấu.
- [ ] Domain tests đạt.
- [ ] Runtime đạt.

---

# 9. Step 5 — Kiểm tra residual nominal

## Metrics

- Mean.
- Variance.
- Covariance.
- Skewness.
- Kurtosis.
- ACF.
- PACF.
- Ljung–Box.
- Drift theo thời gian.
- Drift theo battery.
- Drift theo yaw.
- Drift theo payload.

## Mục tiêu

\[
E[\mathbf r\mid mode]
\]

ổn định.

Không yêu cầu mean bằng 0 tuyệt đối.

## Phải đạt

- Covariance positive definite.
- Không có drift lớn giữa train và test.
- Residual không phụ thuộc mạnh vào một biến chưa đưa vào model.
- Autocorrelation đủ thấp hoặc được xử lý.

### Trạng thái tiến độ

- [ ] Hover residual report hoàn tất.
- [ ] Moving residual report hoàn tất.
- [ ] ACF/Ljung–Box hoàn tất.
- [ ] Covariance stability đạt.
- [ ] Drift analysis đạt.

---

# 10. Step 6 — Kiểm tra spatial whitening

Sau whitening:

\[
\mathbf z_k
=
L^{-1}(\mathbf r_k-\mu)
\]

Kiểm tra:

- Mean gần 0.
- Covariance gần identity.
- Cross-correlation \(x-y\) thấp.
- Không numerical instability.

Tiêu chí gợi ý:

```text
|mean(z_i)| < 0.1
diag(cov(z)) trong khoảng [0.8, 1.2]
|off-diagonal| < 0.15
```

Các ngưỡng này phải điều chỉnh theo dữ liệu thật.

### Trạng thái tiến độ

- [ ] Hover whitening đạt.
- [ ] Moving whitening đạt.
- [ ] Numerical check đạt.
- [ ] Train/test consistency đạt.

---

# 11. Step 7 — Kiểm tra Mahalanobis Detector

## 11.1. Test nominal

Đo:

```text
false alarms/hour
false positive rate
score distribution
```

## 11.2. Test gust

Đo:

```text
true positive rate
detection delay
peak score
missed gust count
```

## 11.3. Test command transient

Bắt buộc:

- Step command không gió.
- Đổi hướng không gió.
- Dừng không gió.
- Hover-to-moving.
- Moving-to-hover.

## Tiêu chí khuyến nghị

```text
false alarms < 1 lần / 10 phút trong nominal test
gust detection recall >= 80%
median gust detection delay <= 20 ms tại 100 Hz
```

Latency lấy từ rising edge đầu tiên của `aura_wind_active_label` trong raw
scenario, trước detector warmup hoặc mode segmentation. P95 latency được report
nhưng không thay thế median gate; nếu gust recall dưới 80% thì latency không thể
làm acceptance PASS.

Nếu detector dùng debounce 2 mẫu:

```text
delay tối thiểu khoảng 20 ms
```

### Trạng thái tiến độ

- [ ] Nominal false alarm đo xong.
- [ ] Gust recall đo xong.
- [ ] Delay đo xong.
- [ ] Command transient test đạt.
- [ ] Threshold được khóa.

---

# 12. Step 8 — Kiểm tra CUSUM Detector

## Test

- Gió yếu hằng.
- Bias nhỏ kéo dài.
- Gió đổi dấu.
- Noise không gió.
- Model bias.
- Duplicate samples.
- Missing samples.

## Metrics

- Detection delay.
- Average run length.
- False alarm rate.
- Reset time.
- Clear time.
- Sensitivity theo \(\kappa\).

## Tiêu chí khuyến nghị

```text
steady wind recall >= 80%
false alarms < 1 lần / 10 phút
không tích lũy khi sample_is_new = false
không tăng state khi data invalid
```

### Trạng thái tiến độ

- [ ] Weak-wind tests đạt.
- [ ] False alarm đạt.
- [ ] Duplicate guard đạt.
- [ ] Invalid-data freeze đạt.
- [ ] Reset/clear logic đạt.

---

# 13. Step 9 — Kiểm tra detector kết hợp

Logic:

\[
wind\_active
=
Mahalanobis
\lor
CUSUM
\]

Đánh giá:

- Precision.
- Recall.
- F1.
- ROC/PR curve.
- Detection delay.
- False alarms/hour.
- Detection theo từng mức gió.
- Detection theo từng mode.

Mục tiêu:

```text
Mahalanobis xử lý gust
CUSUM xử lý steady wind
kết hợp không làm false alarm tăng quá mức
```

Tiêu chí khuyến nghị:

```text
overall precision >= 80%
overall recall >= 80%
F1 >= 0.80
```

Các ngưỡng phải điều chỉnh theo dataset và yêu cầu an toàn.

### Trạng thái tiến độ

- [ ] Combined detector report hoàn tất.
- [ ] Mode-specific metrics hoàn tất.
- [ ] Wind-level metrics hoàn tất.
- [ ] Threshold khóa.

---

# 14. Step 10 — Kiểm tra confidence

Kiểm tra:

- Monotonicity.
- Bound \([0,1]\).
- Rate limit.
- Clear hysteresis.
- Response với spike.
- Response với persistent wind.
- Response khi data quality giảm.

Phải đạt:

```text
không nhảy NaN
không vượt [0,1]
không chattering
giảm về 0 khi invalid kéo dài
```

### Trạng thái tiến độ

- [ ] Bound tests đạt.
- [ ] Rate-limit tests đạt.
- [ ] Quality coupling đạt.
- [ ] Clear behavior đạt.

---

# 15. Step 11 — Kiểm tra quality gates

Các trường hợp:

- Estimator reset.
- Sensor dropout.
- Duplicate timestamp.
- Stale velocity.
- Actuator saturation.
- Takeoff.
- Landing.
- Out-of-domain feature.
- Command mất.
- Offboard mất.

Phải đạt:

```text
không cập nhật CUSUM sai
không tăng confidence sai
output valid phản ánh đúng trạng thái
fallback prediction hoạt động
```

### Trạng thái tiến độ

- [ ] Tất cả edge cases được test.
- [ ] Không false compensation trigger.
- [ ] Safe output đạt.
- [ ] Event log đầy đủ.

---

# 16. Step 12 — Regression tests

Mục tiêu: mọi thay đổi code không làm kết quả thay đổi ngoài tolerance.

Lưu golden dataset nhỏ.

So sánh:

```text
prediction
residual
Mahalanobis score
CUSUM state
confidence
mode
valid flags
```

Tolerance:

- Float32/Float64 phù hợp.
- Python/C++ phù hợp.
- Không yêu cầu bit-identical nếu kiến trúc số khác.

### Trạng thái tiến độ

- [ ] Golden dataset được khóa.
- [ ] Regression test tự động.
- [ ] Tolerance được định nghĩa.
- [ ] CI chạy thành công.

---

# 17. Step 13 — Python/C++ parity

Chạy cùng input qua:

```text
Python reference
C++ runtime
```

So sánh:

\[
|\hat v_{python}-\hat v_{cpp}|<\epsilon_v
\]

\[
|J_{python}-J_{cpp}|<\epsilon_J
\]

\[
|S_{python}-S_{cpp}|<\epsilon_S
\]

\[
|g_{python}-g_{cpp}|<\epsilon_g
\]

### Phải đạt

```text
100% test samples trong tolerance
```

### Trạng thái tiến độ

- [ ] Predictor parity đạt.
- [ ] Detector parity đạt.
- [ ] Confidence parity đạt.
- [ ] Mode parity đạt.

---

# 18. Step 14 — Runtime benchmark

Tần số mục tiêu:

\[
100\text{ Hz}
\]

\[
T_s=10\text{ ms}
\]

Đo:

- Average.
- Median.
- P95.
- P99.
- Worst-case.
- Jitter.
- Deadline misses.
- Memory.
- CPU utilization.

## Tiêu chí

| Chỉ tiêu | Yêu cầu |
|---|---:|
| Average | < 1.5 ms |
| P99 | < 3 ms |
| Worst-case | < 4 ms |
| Deadline miss | 0 |
| Memory growth | 0 |
| CPU headroom hệ thống | ≥40% |

Benchmark phải chạy:

```text
ít nhất 30 phút liên tục
```

### Trạng thái tiến độ

- [ ] Desktop benchmark.
- [ ] Target hardware benchmark.
- [ ] 30-minute soak test.
- [ ] Không memory leak.
- [ ] Không deadline miss.

---

# 19. Step 15 — Noise và robustness tests

Test:

- Sensor noise tăng.
- Timestamp jitter.
- 1% missing.
- 5% missing.
- Battery level khác.
- Yaw khác.
- Payload khác.
- Wind direction chưa thấy.
- Command pattern mới.

Phải xác định:

- Vùng hoạt động hợp lệ.
- Vùng degraded.
- Vùng invalid.

### Trạng thái tiến độ

- [ ] Noise sweep hoàn tất.
- [ ] Missing-data sweep hoàn tất.
- [ ] Payload test hoàn tất.
- [ ] Generalization test hoàn tất.
- [ ] Domain limits được ghi.

---

# 20. Step 16 — Software-in-the-loop

SITL test:

```text
Hover no wind
Hover gust
Hover steady wind
Moving command no wind
Moving + crosswind
Moving + command step + gust
sensor reset
communication delay
```

AURA chưa điều khiển actuator; chỉ log output.

Phải đạt:

- Mode đúng.
- Detector đúng.
- Confidence ổn định.
- Không crash.
- Không timing overrun.

### Trạng thái tiến độ

- [ ] SITL nominal.
- [ ] SITL gust.
- [ ] SITL steady.
- [ ] SITL Moving.
- [ ] SITL faults.

---

# 21. Step 17 — Hardware-in-the-loop hoặc replay

Replay flight logs trên target hardware.

Kiểm tra:

- Same outputs.
- Runtime.
- Timestamp behavior.
- Data dropout.
- CPU load.

### Trạng thái tiến độ

- [ ] Log replay hoàn tất.
- [ ] Target timing đạt.
- [ ] Output consistency đạt.
- [ ] No crash.

---

# 22. Step 18 — Flight test shadow mode

AURA chạy nhưng chưa dùng để bù.

Các giai đoạn:

1. Indoor nominal.
2. Outdoor low wind.
3. Hover controlled fan.
4. Moving controlled fan.
5. Natural wind.

Phải log toàn bộ.

Không kết nối confidence trực tiếp vào AEGIS trước khi shadow mode đạt.

### Trạng thái tiến độ

- [ ] Indoor shadow.
- [ ] Outdoor shadow.
- [ ] Hover wind shadow.
- [ ] Moving wind shadow.
- [ ] Safety review.

---

# 23. Acceptance matrix

| Hạng mục | Bắt buộc |
|---|---|
| Artifact integrity | PASS |
| Unit tests | PASS |
| Predictor test | PASS |
| CELU A/B test | PASS |
| Residual stability | PASS |
| Whitening | PASS |
| Mahalanobis | PASS |
| CUSUM | PASS |
| Combined detector | PASS |
| Confidence | PASS |
| Quality gates | PASS |
| Regression | PASS |
| Python/C++ parity | PASS |
| Runtime | PASS |
| Robustness | PASS |
| SITL/replay | PASS |
| Shadow flight | PASS |

Nếu bất kỳ mục bắt buộc nào FAIL:

```text
không ghi đè artifact production
```

---

# 24. Acceptance report

Sinh file:

```text
reports/current/acceptance_report.md
```

Nội dung:

- Dataset hash.
- Git commit.
- Config hash.
- Predictor metrics.
- Detector metrics.
- Runtime metrics.
- Robustness.
- Known limitations.
- Pass/fail.
- Người kiểm tra.
- Ngày kiểm tra.

---

# 25. Lệnh kiểm tra chuẩn

```bash
python scripts/evaluate_aura.py \
    --dataset data/current \
    --model artifacts/current \
    --output reports/current.tmp \
    --full
```

Sau đó:

```bash
python scripts/accept_aura.py \
    --report reports/current.tmp \
    --overwrite-current-on-pass
```

Không cho phép ghi đè report/artifact nếu test fail.

---

# 26. Definition of Done

> AURA được xem là hoàn tất khi predictor, residual detector, confidence và quality gates đều đạt trên test set độc lập; Python và C++ tương đương; runtime 100 Hz không deadline miss; shadow-mode flight không xuất hiện false trigger nguy hiểm; và artifact hiện tại chỉ được ghi đè sau khi toàn bộ acceptance matrix PASS.
