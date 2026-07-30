# Pipeline validation summary

Last updated: 2026-07-30. Đây là hồ sơ gọn để có thể xóa raw data, HTML và PNG
của các trial đã bị supersede mà vẫn giữ được kết luận kỹ thuật chính.

## Cấu hình được chọn làm mốc

- Strong-wind balanced candidate: `strong_wind_aegis_pid_cap25_02`.
- AEGIS cap/norm: `2.5 m/s²`; axis: `2.0 m/s²`.
- PID tại mốc cap25: `Kp=0.8`, `Ki=0.2`, `Kd=0.10`, D tau `0.08 s`.
- Strong-wind scenario file SHA256:
  `632c0559ce7520be75d93cfb09b11c36bb10cabe0bf135d7989795c30026e20a`.
- Input của scenario strong-wind hiện chỉ có `||v_ref||=0.65 m/s`; chưa xác
  nhận toàn envelope `vx=±3.0 m/s`, `vy=±2.5 m/s`.

## AURA

- Strong-wind event recall: `18/18`, gust/ramp/steady đều `6/6`.
- Boundary-adjusted false alarms: `0`; F1: `0.9399`.
- Detection latency median: `5.77 ms`; gust median: `1.63 ms`; gust p95:
  `28.62 ms`.
- Raw replay có 7 boundary false alarms; không dùng raw false-alarm count làm
  acceptance cuối.

## WISE

- Observer được chọn: HGDO.
- Strong-wind replay: event recall `18/18`, vector RMSE tổng `0.316 m/s²`.
- RMSE theo lực: 5 N `0.173`, 10 N `0.299`, 15 N `0.425 m/s²`.
- Direction error median `0.775°`; latency median khoảng `185 ms`.
- UIO bị loại cho strong wind vì overestimate biên độ.

## AEGIS strong-wind history

Các RMS dưới đây chỉ tính disturbance-active, cùng bộ 18 scenario 5/10/15 N.

| Trial | Active RMS | Gust | 5 N | 10 N | 15 N | Wins | Kết luận |
|---|---:|---:|---:|---:|---:|---:|---|
| current | 1.095 | 1.269 | 0.489 | 1.024 | 1.519 | 10/18 | feedforward cũ không đủ |
| contract | 0.779 | 1.008 | 0.391 | 0.692 | 1.090 | 18/18 | HGDO/safety contract |
| fast10 | 0.777 | 0.977 | 0.344 | 0.656 | 1.124 | 17/18 | tốt lực thấp, xấu 15 N |
| PI04 | 0.770 | 0.976 | 0.338 | 0.680 | 1.097 | 18/18 | PI cải thiện nhỏ |
| PID cap20 | 0.755 | 0.984 | 0.342 | 0.682 | 1.061 | 18/18 | peak tốt hơn, gust giảm |
| **PID cap25** | **0.703** | **0.927** | **0.321** | **0.629** | **0.992** | **18/18** | mốc cân bằng tốt nhất |
| PID cap275 | 0.695 | 0.973 | 0.353 | 0.622 | 0.969 | 17/18 | loại: gust/5 N/jitter xấu |
| latency08 hard switch | 0.684 | 0.962 | 0.331 | 0.594 | 0.971 | 17/18 | loại: jitter/overshoot |

Cap25 transient: peak error `0.962 m/s`, IAE `2.974 m`, overshoot `0.511 m/s`.
Safety cap25: hard saturation `0`, minimum motor headroom `0.0299`, maximum
motor command `0.9701`, maximum tilt xấp xỉ `29.9°`.

Cap275 acceleration jitter RMS là `0.1216 m/s²`; latency08 hard-switch là
`0.1300 m/s²`, so với baseline khoảng `0.050 m/s²`. Điều này chỉ ra hard gain
transition/PX4 interaction là nguồn jitter lớn hơn riêng nhánh D.

## Weak-wind và hover

- Hover comparison: cải thiện RMS `14.028%`, thắng `14/16`.
- Random XY paired03: cải thiện `8.018%`, thắng `11/12`.
- Fresh-seed random XY: cải thiện `6.046%`, thắng `11/12`.
- Moving duration22 disturbance-active: cải thiện `21.208%`, thắng `12/12`.

## Motor capability

- Position-hold/motor-headroom exhaustion xuất hiện trong khoảng
  `20.07–21.92 N` với drone 2.3 kg.
- Đây không phải quyền tăng AEGIS cap trực tiếp: headroom còn phụ thuộc tilt,
  velocity, direction và nominal PX4 demand.

## Trạng thái hiện tại

Smooth-gain 0.8 s đạt active RMS `0.675 m/s`, gust `0.919`, 5 N `0.284`,
10 N `0.571`, 15 N `0.979`, wins `18/18`; jitter `0.0977 m/s²`. Safety:
hard saturation 0, motor headroom tối thiểu `0.0278`, motor max `0.9722`, tilt
`29.9°`. Recovery P+D 1.0 s bị loại: active RMS `0.689`, jitter `0.126`,
wins `17/18`. Fall10 không gate theo wind giảm overshoot còn `0.500` nhưng
làm active RMS `0.695` và jitter `0.116`, nên bị loại. Source hiện chỉ
dùng fall rate 10 m/s³ sau wind clear; active path giữ 5 m/s³. Trial gated
clear-fall vẫn có active RMS `0.687` và jitter `0.120`; jitter theo scenario
biến thiên mạnh hơn baseline. Candidate tiếp theo chỉ hạ output
`filter_alpha` từ `0.8` xuống `0.6`, không đổi gain, cap hoặc rate limit.
Trial smooth06 đạt jitter `0.0879 m/s²` và active RMS `0.696`, nhưng overshoot
tăng thành `0.649 m/s` do low-pass cũng làm chậm pha clear. Source hiện bypass
low-pass chỉ khi wind clear; fall-rate limit 10 m/s³ vẫn còn hiệu lực.
Trial clearfast giữ active RMS `0.696`, giảm jitter còn `0.0809 m/s²`, nhưng
overshoot vẫn `0.640 m/s`; kết luận overshoot là velocity recovery thay vì
compensation decay. Recovery P-only cũng bị loại: active RMS `0.694`, jitter
`0.0830`, overshoot `0.636` và wins overshoot `8/18`. Đỉnh overshoot xuất hiện
median `0.36 s` sau force-clear, trước AURA clear dwell `0.6 s`. Candidate tiếp
theo phải được đánh giá lại trên physical-wind scenario; alignment gate thử
nghiệm đã được gỡ vì làm đổi contract vector feedforward trước khi có bằng
chứng. Low-pass `0.6` được giữ cả khi clear vì bypass không tạo cải thiện
overshoot đáng kể và làm lệnh sắc hơn.
