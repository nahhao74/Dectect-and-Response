# AEGIS — Giai đoạn 2: Observer Selection, Mode-aware Compensation và Safety Limits

## 1. Mục tiêu

Giai đoạn này triển khai:

1. Chọn HGDO hoặc UIO.
2. Chuyển observer an toàn.
3. Áp dụng compensation riêng cho Hover và Moving.
4. Giới hạn correction theo khả năng UAV.
5. Fallback về PX4 nominal khi dữ liệu không đáng tin cậy.

## 2. Chính sách ghi đè

Chỉ dùng:

```text
selection/current/
config/current/
artifacts/current/
```

Không tạo phiên bản nhỏ.

Mọi thay đổi selector hoặc safety limit phải:

1. Build vào thư mục tạm.
2. Chạy unit test.
3. Chạy replay.
4. Chạy fault injection.
5. Atomic replace khi PASS.

---

# STEP 1 — Load Observer Selection Policy

Đọc:

```text
selection/current/selected_observer.yaml
```

Hỗ trợ:

```text
single
mode_specific
manual_test
```

Ví dụ:

```yaml
selection:
  strategy: mode_specific
  hover: HGDO
  moving: UIO
  allow_backup: true
```

## Phải đạt

- [ ] Checksum hợp lệ.
- [ ] Hash WISE khớp.
- [ ] Observer tồn tại.
- [ ] File lỗi → `NONE`.
- [ ] Không chọn mặc định âm thầm.
- [ ] Manual mode chỉ dùng test.

---

# STEP 2 — Observer Validity Gate

Observer hợp lệ khi:

```text
valid = true
stale = false
quality >= q_min
estimate finite
norm <= physical limit
timestamp age <= stale limit
```

Cổng bổ sung:

- SAGE data quality hợp lệ.
- PX4 estimator hợp lệ.
- Không disarmed/landed.
- Không runtime fault.

## Checklist

- [ ] HGDO validity.
- [ ] UIO validity.
- [ ] Timestamp age.
- [ ] Physical bounds.
- [ ] Quality threshold.
- [ ] Finite check.

---

# STEP 3 — Observer Selector

Luật:

```python
preferred = policy.for_mode(mode)

if preferred.valid:
    select preferred
elif backup_allowed and backup.valid:
    select backup
else:
    select NONE
```

Output phải chứa:

```text
selected_type
selected_estimate
selected_quality
selection_reason
selection_timestamp
```

## Yêu cầu

- Không fusion trong selector cơ bản.
- Có minimum dwell time.
- Có flapping detector.
- Có backup policy.
- Không chọn estimate stale.

## Checklist

- [ ] Preferred selection.
- [ ] Backup selection.
- [ ] Both invalid.
- [ ] Reason codes.
- [ ] Dwell time.
- [ ] Flapping protection.

---

# STEP 4 — Soft Observer Transition

Khi đổi observer:

\[
\hat{\mathbf d}_{blend}
=
(1-\beta)\hat{\mathbf d}_{old}
+
\beta\hat{\mathbf d}_{new}
\]

\[
\beta_{k+1}
=
\min(1,\beta_k+\Delta\beta)
\]

## Yêu cầu

- Không hard switch khi hai estimate chênh lớn.
- Có transition timeout.
- Observer mới invalid → quay lại old hoặc ramp zero.
- Log đầy đủ transition.
- Rate limit vẫn áp dụng sau blend.

## Checklist

- [ ] Blend logic.
- [ ] Timeout.
- [ ] Invalid new observer.
- [ ] No output step.
- [ ] Transition event log.

---

# STEP 5 — Mode-aware Gain Management

Tách:

```text
K_hover
K_moving
K_parallel
K_perpendicular
```

Gain thay đổi mềm khi mode đổi:

\[
K_k
=
(1-\alpha_m)K_{old}
+
\alpha_mK_{new}
\]

## Yêu cầu

- Không dùng chung gain nếu chưa chứng minh.
- Có min/max.
- Quality giảm → gain không tăng.
- Saturation → gain giảm hoặc giữ.
- Mode transition không tạo bước nhảy.

## Checklist

- [ ] Hover gains.
- [ ] Moving gains.
- [ ] Gain bounds.
- [ ] Mode blend.
- [ ] Quality scheduling.
- [ ] Saturation scheduling.

---

# STEP 6 — Hover Compensation

\[
\mathbf a_{comp,H}
=
-g_{eff}K_H\hat{\mathbf d}
\]

## Yêu cầu

- Position setpoint bất biến.
- Không dùng position error làm wind detector.
- Không tích phân vô hạn.
- Compensation giảm mềm khi wind clear.
- Có Hover acceleration limit.
- Không bù khi landed/disarmed.

## Checklist

- [ ] Position invariant.
- [ ] Wind-clear decay.
- [ ] Anti-windup.
- [ ] Land/disarm guard.
- [ ] Hover limit.

---

# STEP 7 — Moving Compensation

\[
\mathbf a_{comp,M}
=
-g_{eff}K_M\hat{\mathbf d}
\]

Hoặc command frame:

\[
\mathbf a_{comp,M}
=
-g_{eff}
\left(
K_\parallel d_\parallel\mathbf e_\parallel
+
K_\perp d_\perp\mathbf e_\perp
\right)
\]

## Yêu cầu

- Không overwrite `vx_ref, vy_ref`.
- Không dùng future path.
- Không tạo lag lớn khi command đổi.
- Có Moving compensation limit.
- Có command reversal test.

## Checklist

- [ ] Command invariant.
- [ ] Step command.
- [ ] Direction reversal.
- [ ] Near-zero command.
- [ ] Moving limit.

---

# STEP 8 — Confidence và Agreement Gate

\[
g_{eff}
=
g_{SAGE}
q_{data}
q_{observer}
q_{agreement}
q_{runtime}
\]

Nếu cả HGDO và UIO valid:

\[
e_{HU}
=
\|\hat{\mathbf d}_H-\hat{\mathbf d}_U\|
\]

\[
q_{agreement}
=
\operatorname{clip}
\left(
1-\frac{e_{HU}}{e_{max}},
0,1
\right)
\]

Nếu chỉ một observer valid, sử dụng policy riêng, không mặc định `q_agreement=1` nếu chưa quy định.

## Checklist

- [ ] Confidence bound.
- [ ] Agreement calculation.
- [ ] Single-observer policy.
- [ ] Rise/fall limits.
- [ ] No chattering.

---

# STEP 9 — Safety Limit Hierarchy

Thứ tự bắt buộc:

```text
raw compensation
→ per-axis limit
→ norm limit
→ tilt/thrust reserve
→ rate limit
→ low-latency filter
→ finite check
```

## Per-axis

\[
|a_x|\le a_{x,max}
\]

\[
|a_y|\le a_{y,max}
\]

## Norm

\[
\|\mathbf a\|\le a_{max}
\]

## Rate

\[
\|\mathbf a_k-\mathbf a_{k-1}\|
\le \dot a_{max}T_s
\]

## Checklist

- [ ] Per-axis limit.
- [ ] Norm limit.
- [ ] Rate limit.
- [ ] Filter.
- [ ] Final finite check.
- [ ] Flags đúng.

---

# STEP 10 — Tilt và Thrust Reserve

Gần đúng:

\[
a_{xy}
\approx g\tan\theta
\]

Reserve:

\[
a_{reserve}
=
g\tan
(\theta_{max}-\theta_{current}-\theta_{margin})
\]

Giới hạn:

\[
a_{comp,max}
\le a_{reserve}
\]

Nếu thrust reserve thấp:

- Giảm compensation.
- Không tăng tilt demand.
- Chuyển degraded nếu kéo dài.

## Checklist

- [ ] Tilt reserve.
- [ ] Thrust reserve.
- [ ] Margin có nguồn.
- [ ] High-tilt test.
- [ ] Low-battery test.
- [ ] Low-thrust-reserve test.

---

# STEP 11 — Saturation Monitor và Anti-windup

Theo dõi:

```text
observer saturated
compensation saturated
rate limiter active
PX4 tilt saturated
PX4 thrust saturated
```

Nếu saturation kéo dài:

1. Freeze hoặc back-calculate velocity correction integrator.
2. Giảm adaptive gain.
3. Giảm effective confidence.
4. Đánh dấu DEGRADED.
5. Log event.

## Checklist

- [ ] Saturation flags.
- [ ] Persistent timer.
- [ ] Anti-windup.
- [ ] Gain reduction.
- [ ] Recovery.
- [ ] No integral runaway.

---

# STEP 12 — Stale Data Guard

Không dùng observer output nếu:

\[
t_{now}-t_{observer}>T_{stale}
\]

Khuyến nghị ban đầu:

```text
T_stale = 20–30 ms
```

Khi stale:

1. Thử backup observer.
2. Nếu không có, ramp compensation về 0.
3. Không giữ estimate cũ vô hạn.

## Checklist

- [ ] Stale threshold.
- [ ] Backup path.
- [ ] Ramp zero.
- [ ] No hold-forever.
- [ ] Recovery test.

---

# STEP 13 — Fallback State Machine

```text
NORMAL
  ↓ quality giảm
DEGRADED
  ↓ không observer hợp lệ
RAMP_TO_ZERO
  ↓ correction = 0
PX4_NOMINAL_ONLY
```

Failsafe PX4 luôn ưu tiên hơn AEGIS.

## Yêu cầu

- Hysteresis.
- Minimum recovery time.
- Reason code.
- Không quay NORMAL sau một mẫu tốt.
- Compensation về 0 có rate limit.

## Checklist

- [ ] State machine.
- [ ] Hysteresis.
- [ ] Recovery timer.
- [ ] Reason codes.
- [ ] PX4 priority.
- [ ] Safe ramp.

---

# STEP 14 — Runtime Watchdog

Kiểm tra:

```text
SAGE heartbeat
WISE heartbeat
AEGIS heartbeat
PX4 estimator
Offboard status
deadline miss
NaN/Inf
observer flapping
persistent saturation
```

Critical fault:

```text
disable compensation
retain PX4 nominal controller
```

## Checklist

- [ ] Heartbeats.
- [ ] Deadline monitor.
- [ ] NaN/Inf monitor.
- [ ] Flapping monitor.
- [ ] Saturation monitor.
- [ ] Safe disable.

---

# STEP 15 — Clean Code và Module hóa

Classes:

```text
ObserverPolicyLoader
ObserverValidityGate
ObserverSelector
ObserverTransitionManager
ModeGainManager
HoverCompensator
MovingCompensator
ConfidenceGate
SafetyLimiter
SaturationMonitor
StaleDataGuard
FallbackManager
RuntimeWatchdog
```

Quy tắc:

- Không class “Everything”.
- Không duplicate safety logic.
- Không global mutable state.
- Không hard-code limit.
- Không logging blocking.
- Fixed-size data.
- Explicit enums.
- Unit tests từng class.

## Checklist

- [ ] Static analysis.
- [ ] Formatting.
- [ ] Coverage ≥90% line.
- [ ] Coverage ≥85% branch.
- [ ] Không circular dependency.
- [ ] Không dynamic allocation runtime.

---

# STEP 16 — Runtime Budget

| Thành phần | Average | Worst-case |
|---|---:|---:|
| Selection | <0.1 ms | <0.3 ms |
| Transition | <0.1 ms | <0.3 ms |
| Compensation | <0.2 ms | <0.5 ms |
| Safety limits | <0.3 ms | <1.0 ms |
| PX4 output | <0.2 ms | <0.5 ms |
| Tổng AEGIS | <0.8 ms | <3.0 ms |

## Phải đạt

- [ ] P99 <2 ms.
- [ ] WCET <3 ms.
- [ ] Deadline miss = 0.
- [ ] Memory growth = 0.
- [ ] CPU headroom ≥40%.

---

# Definition of Done

Giai đoạn 2 hoàn tất khi AEGIS chọn đúng observer, chuyển observer và mode không tạo bước nhảy, mọi correction đều đi qua giới hạn vật lý, stale/fault dẫn đến fallback an toàn, và cấu hình chỉ được ghi đè khi tất cả test PASS.
