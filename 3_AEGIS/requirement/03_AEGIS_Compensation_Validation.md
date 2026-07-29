# AEGIS — Giai đoạn 3: Kiểm chứng Chất lượng Bù và Nghiệm thu Closed-loop

## 1. Mục tiêu

Xác minh toàn bộ chuỗi:

```text
AURA → WISE → AEGIS → PX4 → UAV
```

AEGIS chỉ được nghiệm thu khi:

- Bù đúng dấu.
- Bù đúng biên độ.
- Hover ổn định hơn.
- Moving bám command tốt hơn.
- Không làm xấu điều kiện không gió.
- Không tạo oscillation hoặc saturation nguy hiểm.
- Fallback hoạt động.
- Runtime 100 Hz đạt.
- Kết quả lặp lại có ý nghĩa thống kê.

## 2. Chính sách báo cáo

Chỉ dùng:

```text
reports/current/
acceptance/current/
```

Không tạo phiên bản nhỏ.

Chạy vào thư mục tạm và chỉ atomic replace khi acceptance PASS.

---

# STEP 1 — Khóa Baseline

Cấu hình:

```text
A: PX4 nominal, compensation OFF
B: AURA + WISE + AEGIS ON
```

Nếu so observer:

```text
B1: HGDO + AEGIS
B2: UIO + AEGIS
```

Giữ cố định:

- PX4 gains.
- AURA model.
- WISE parameters.
- AEGIS gains/limits.
- Payload.
- Battery range.
- Command.
- Wind source.

## Checklist

- [ ] Baseline hash.
- [ ] PX4 parameter hash.
- [ ] Test metadata.
- [ ] Không tuning giữa các lần so sánh.
- [ ] Có ít nhất 5 lần lặp/scenario.

---

# STEP 2 — Kiểm tra Artifact Integrity

Kiểm tra:

- AURA hash.
- WISE hash.
- AEGIS hash.
- Selection policy hash.
- PX4 parameter hash.
- Checksum.
- Schema.
- Unit/frame.

## Phải đạt

```text
100% integrity PASS
```

## Checklist

- [ ] AURA.
- [ ] WISE.
- [ ] AEGIS.
- [ ] PX4.
- [ ] Frame/unit.
- [ ] No NaN/Inf.

---

# STEP 3 — Kiểm tra Zero-wind Behavior

AEGIS không được làm xấu bay khi không gió.

## Hover

- RMS position error.
- Peak position error.
- Tilt RMS.
- Compensation RMS.
- False activation duration.
- Saturation percentage.

## Moving

- Velocity RMSE.
- Rise time.
- Overshoot.
- Direction error.
- Compensation RMS.

## Cổng bắt buộc

- Không oscillation.
- Không false compensation kéo dài.
- RMS error không tăng quá 10%.
- Saturation không tăng đáng kể.
- Không mode chattering.

## Checklist

- [ ] Hover no wind.
- [ ] Moving no wind.
- [ ] Step command no wind.
- [ ] Mode transition no wind.
- [ ] False activation report.

---

# STEP 4 — Kiểm tra Dấu Bù

Nếu:

\[
d_x>0
\]

thì:

\[
a_{comp,x}<0
\]

Kiểm tra:

```text
+x
-x
+y
-y
45°
135°
225°
315°
```

## Cổng bắt buộc

```text
100% sign test PASS
```

Nếu FAIL, cấm flight test.

## Checklist

- [ ] ±x.
- [ ] ±y.
- [ ] Bốn hướng chéo.
- [ ] Frame conversion.
- [ ] NED/ENU sign.

---

# STEP 5 — Kiểm tra Biên độ Bù

Luật:

\[
\mathbf a_{comp}
=
-g_{eff}K_d\hat{\mathbf d}
\]

Tỷ lệ:

\[
R_k
=
\frac{\|\mathbf a_{comp,k}\|}
{\|\hat{\mathbf d}_k\|+\epsilon}
\]

So sánh với:

\[
g_{eff}K_d
\]

Đo:

- Gain thực.
- Bias.
- Saturation.
- Rate limiting.
- Output delay.

## Checklist

- [ ] Gain thực khớp config.
- [ ] Không overcompensation.
- [ ] Không undercompensation bất thường.
- [ ] Saturation flag đúng.
- [ ] Rate limit đúng.
- [ ] Confidence mapping đúng.

---

# STEP 6 — Hover Wind Test

Scenario:

```text
weak steady wind
medium steady wind
strong steady wind
step gust
short gust
ramp wind
direction change
diagonal wind
```

Metric:

\[
RMSE_p
=
\sqrt{
\frac{1}{N}
\sum_k
\|
\mathbf p_k-\mathbf p_{ref}
\|^2
}
\]

Thêm:

- Peak excursion.
- Settling time.
- Time-to-compensation.
- Tilt peak.
- Control effort.
- Saturation duration.

## Mục tiêu khuyến nghị

So với OFF:

- RMS position error giảm ≥20%.
- Peak excursion giảm ≥15%.
- Không oscillation.
- Không sustained saturation.

## Checklist

- [ ] Weak.
- [ ] Medium.
- [ ] Strong.
- [ ] Gust.
- [ ] Direction change.
- [ ] Diagonal.
- [ ] Repeated trials.

---

# STEP 7 — Moving Wind Test

Moving bám command tức thời.

Metric:

\[
RMSE_v
=
\sqrt{
\frac{1}{N}
\sum_k
\|
\mathbf v_k-\mathbf v_{ref,k}
\|^2
}
\]

Command-frame errors:

\[
e_\parallel
=
\mathbf e_\parallel^T
(\mathbf v-\mathbf v_{ref})
\]

\[
e_\perp
=
\mathbf e_\perp^T
(\mathbf v-\mathbf v_{ref})
\]

Scenario:

```text
headwind
tailwind
crosswind
diagonal wind
step command + gust
direction reversal + wind
stop-to-hover + persistent wind
```

## Mục tiêu khuyến nghị

- Velocity RMSE giảm ≥15%.
- Crosswind \(e_\perp\) RMS giảm ≥20%.
- Overshoot không tăng quá 10%.
- Không tăng command latency quá mức.

## Checklist

- [ ] Headwind.
- [ ] Tailwind.
- [ ] Crosswind.
- [ ] Diagonal.
- [ ] Step + gust.
- [ ] Reversal.
- [ ] Stop-to-hover.

---

# STEP 8 — Command Transient Quality

Test không gió và có gió:

- Step \(v_x\).
- Step \(v_y\).
- Diagonal step.
- 90° change.
- 180° reversal.
- Stop.
- Hover-to-Moving.
- Moving-to-Hover.

Đo:

- Extra overshoot.
- Compensation peak.
- Mode transition jerk.
- Time to settle.
- False compensation duration.

## Phải đạt

- [ ] Không correction spike nguy hiểm.
- [ ] Command semantics giữ nguyên.
- [ ] Không dùng future path.
- [ ] Mode transition mượt.
- [ ] Overshoot trong limit.

---

# STEP 9 — Observer Transition Test

Nếu có backup hoặc mode-specific observer:

```text
HGDO → UIO
UIO → HGDO
preferred invalid
backup recovery
observer flapping
transition while wind active
```

Đo:

- Compensation step.
- Jerk.
- Position/velocity deviation.
- Transition duration.

## Cổng bắt buộc

- Không vượt rate limit.
- Không chattering.
- Không mất bù kéo dài.
- Không stale estimate.

## Checklist

- [ ] HGDO→UIO.
- [ ] UIO→HGDO.
- [ ] Backup.
- [ ] Recovery.
- [ ] Flapping.
- [ ] Active-wind transition.

---

# STEP 10 — Safety Limit Verification

Test riêng:

- Per-axis limit.
- Norm limit.
- Rate limit.
- Tilt reserve.
- Thrust reserve.
- Low-pass filter.
- Stale timeout.
- NaN/Inf.
- Low quality.
- Persistent saturation.

Mỗi test phải xác minh:

```text
flag
output
fallback
recovery
```

## Checklist

- [ ] Axis limits.
- [ ] Norm.
- [ ] Rate.
- [ ] Tilt.
- [ ] Thrust.
- [ ] Stale.
- [ ] NaN/Inf.
- [ ] Recovery.

---

# STEP 11 — Fallback Verification

Fault injection:

```text
AURA invalid
WISE invalid
both observers invalid
PX4 estimator invalid
Offboard lost
communication delay
deadline miss
thread failure
```

Expected:

```text
NORMAL
→ DEGRADED
→ RAMP_TO_ZERO
→ PX4_NOMINAL_ONLY
```

## Cổng bắt buộc

- PX4 nominal controller còn hoạt động.
- Correction về 0 có kiểm soát.
- Không giữ stale estimate.
- Recovery có hysteresis.

## Checklist

- [ ] AURA failure.
- [ ] WISE failure.
- [ ] Both invalid.
- [ ] Estimator failure.
- [ ] Offboard loss.
- [ ] Deadline miss.
- [ ] Thread failure.

---

# STEP 12 — Control Effort và Saturation

\[
J_u
=
\frac{1}{N}
\sum_k
\|\mathbf a_{comp,k}\|^2
\]

Theo dõi:

- Compensation RMS.
- Peak.
- Saturation percentage.
- Tilt utilization.
- Thrust utilization.
- Motor command variance nếu có.

## Mục tiêu

- Sustained saturation <5% thời gian.
- Không motor oscillation.
- Control effort tăng phải đi kèm cải thiện error.
- Không dùng bù cực lớn để đạt RMSE thấp.

## Checklist

- [ ] Control effort.
- [ ] Saturation.
- [ ] Tilt utilization.
- [ ] Thrust utilization.
- [ ] Motor smoothness.

---

# STEP 13 — End-to-end Latency

\[
T_{total}
=
T_{AURA}
+
T_{WISE}
+
T_{AEGIS}
+
T_{transport}
+
T_{PX4}
\]

Đo:

1. Wind onset → AURA confidence.
2. Confidence → WISE valid estimate.
3. Estimate → AEGIS output.
4. AEGIS output → observed acceleration response.

Mục tiêu AEGIS internal:

- Average <10 ms.
- Worst practical path <20 ms.

## Checklist

- [ ] AURA latency.
- [ ] WISE latency.
- [ ] AEGIS latency.
- [ ] Transport.
- [ ] PX4 response.
- [ ] End-to-end.

---

# STEP 14 — Runtime Benchmark

Tại 100 Hz:

| Metric | Yêu cầu |
|---|---:|
| Average | <0.8 ms |
| P99 | <2 ms |
| WCET | <3 ms |
| Deadline miss | 0 |
| Memory growth | 0 |
| CPU headroom | ≥40% |

Chạy soak test ≥30 phút.

## Checklist

- [ ] Desktop.
- [ ] Target hardware.
- [ ] Soak.
- [ ] No leak.
- [ ] No deadline miss.
- [ ] Jitter report.

---

# STEP 15 — SITL, HIL và Replay

Scenario:

```text
Hover no wind
Hover steady wind
Hover gust
Moving no wind
Moving crosswind
Step command + gust
observer invalid
Offboard loss
sensor reset
```

Phải đạt:

- Không crash.
- Setpoint đúng.
- Fallback đúng.
- Không field PX4 mâu thuẫn.
- Không timing overrun.

## Checklist

- [ ] SITL nominal.
- [ ] SITL wind.
- [ ] SITL faults.
- [ ] HIL/replay.
- [ ] PX4 mapping.

---

# STEP 16 — Shadow Mode

AEGIS tính correction nhưng chưa áp dụng.

Kiểm tra:

- Dấu.
- Biên độ.
- Limits.
- Selector.
- Fallback.
- Timing.

Không active flight nếu shadow mode fail.

## Checklist

- [ ] Indoor.
- [ ] Outdoor.
- [ ] Hover wind.
- [ ] Moving wind.
- [ ] Safety review.

---

# STEP 17 — Active Flight Progression

Thứ tự:

1. Secured/tethered.
2. Low gain.
3. Hover weak wind.
4. Hover medium wind.
5. Moving low command.
6. Moving crosswind.
7. Gust.
8. Final operating envelope.

Không bỏ bước.

## Checklist

- [ ] Secured.
- [ ] Low gain.
- [ ] Weak wind.
- [ ] Medium wind.
- [ ] Moving.
- [ ] Crosswind.
- [ ] Gust.
- [ ] Envelope.

---

# STEP 18 — Statistical Comparison

Mỗi scenario ≥5 lần lặp.

Báo cáo:

- Mean.
- Median.
- 95% CI.
- Paired difference.
- Effect size.
- Session variation.

Không cherry-pick flight.

## Checklist

- [ ] Repeated trials.
- [ ] Confidence intervals.
- [ ] Effect size.
- [ ] Paired analysis.
- [ ] Session consistency.

---

# STEP 19 — Acceptance Matrix

| Hạng mục | Kết quả |
|---|---|
| Artifact integrity | PASS/FAIL |
| Zero-wind behavior | PASS/FAIL |
| Sign correctness | PASS/FAIL |
| Magnitude correctness | PASS/FAIL |
| Hover compensation | PASS/FAIL |
| Moving compensation | PASS/FAIL |
| Command transient | PASS/FAIL |
| Observer transition | PASS/FAIL |
| Safety limits | PASS/FAIL |
| Fallback | PASS/FAIL |
| Runtime | PASS/FAIL |
| SITL/HIL | PASS/FAIL |
| Shadow mode | PASS/FAIL |
| Active flight | PASS/FAIL |
| Overall | PASS/FAIL |

Một safety FAIL → không nghiệm thu.

---

# STEP 20 — Acceptance Artifact

```text
acceptance/current/aegis_acceptance.yaml
```

```yaml
accepted: true

operating_envelope:
  max_horizontal_speed_m_s: ...
  max_disturbance_accel_m_s2: ...
  max_tilt_rad: ...
  payload_range_kg: [...]

performance:
  hover_rms_improvement_percent: ...
  moving_rmse_improvement_percent: ...
  end_to_end_latency_ms: ...

artifacts:
  aura_hash: ...
  wise_hash: ...
  aegis_hash: ...
  px4_parameter_hash: ...
```

Chỉ ghi đè khi PASS.

---

# Lệnh đánh giá chuẩn

```bash
python scripts/evaluate_aegis.py \
    --aura ../aura/artifacts/current \
    --wise ../wise/artifacts/current \
    --aegis artifacts/current \
    --tests tests \
    --output-temp reports/current.tmp \
    --full
```

```bash
python scripts/accept_aegis.py \
    --report reports/current.tmp \
    --acceptance-temp acceptance/current.tmp \
    --overwrite-current-on-pass
```

---

# Definition of Done

AEGIS hoàn tất khi correction đúng dấu và biên độ, cải thiện Hover và Moving so với PX4 nominal, không làm xấu zero-wind behavior, tất cả safety/fallback test PASS, runtime 100 Hz không deadline miss, kết quả lặp lại có ý nghĩa thống kê, và acceptance chỉ được ghi đè khi toàn bộ cổng bắt buộc đạt.
