# Pipeline checkpoint: random-xy-v1

Ngày chốt: 2026-07-29

## Phạm vi đã khóa

- Chỉ điều khiển chuyển động `vx`, `vy` và `vx_vy`; không khóa góc yaw tuyệt đối.
- Baseline và pipeline dùng cùng scenario, cùng lực, hướng gió, vehicle và vị trí spawn.
- Scenario hiện tại: `1_AURA/artifacts/current/random_xy_shadow_scenarios_04`.
- Không dùng map hoặc phép đánh giá corridor trong checkpoint này.
- `1_AURA/data/raw/` là dữ liệu bất biến, không chỉnh sửa hoặc dọn thủ công.

## Runtime đã khóa

Config: `config/pipeline_runtime.yaml`

Schema `2` là nguồn cấu hình duy nhất cho đường dẫn máy, collection/safety,
AURA detector, WISE observers, AEGIS compensation và simulation/visualization.

```yaml
aegis:
  maximum_compensation_m_s2: 0.5
  hover_gain: 0.3
  moving_gain: 1.2
  moving_fast_gain: 0.4
  moving_fast_duration_s: 2.2
  moving_rearm_clear_s: 1.0
  moving_binary_confidence: false
  moving_confidence_exponent: 0.25
  moving_velocity_feedback_gain_s_inv: 0.5
```

## Bằng chứng xác nhận

Campaign: `random_xy_tk_visual_paired_01`

Report: `3_AEGIS/artifacts/current/reports/random_xy_tk_visual_paired_01_comparison_report.json`

| Phạm vi | Baseline RMS | Pipeline RMS | Cải thiện | Wins |
|---|---:|---:|---:|---:|
| Toàn cửa sổ MOVING | 0.245302 m/s | 0.223847 m/s | 8.746% | 11/12 |
| Khi gió active | 0.257704 m/s | 0.212066 m/s | 17.709% | 12/12 |
| Gust khi active | 0.276629 m/s | 0.251756 m/s | 8.991% | 4/4 |

Bộ 12 ảnh paired được lưu tại:
`3_AEGIS/artifacts/current/reports/random_xy_tk_visual_paired_01_paired_response_plots/`.

## Giới hạn đã biết

Pipeline cải thiện đáp ứng vận tốc nhưng chưa khóa sai số vị trí:

| Metric vị trí XY | Baseline | Pipeline | Cải thiện |
|---|---:|---:|---:|
| RMS | 1.550 m | 1.452 m | 6.33% |
| Endpoint RMS | 2.148 m | 2.032 m | 5.41% |
| Peak lớn nhất | 3.514 m | 2.939 m | 16.36% |

Do đó checkpoint này xác nhận cải thiện **velocity response**, chưa tuyên bố đạt
position tracking.

## Dấu vân tay checkpoint

```text
pipeline_runtime.yaml  45f52a440d47f4839edd05b21debe274a90d86da49f7dcbab8b7ad8b07a0534a
scenario YAML          8773b0dfde44aaae4520199c6acb34288d305625f0c1676dce8647abc7aebe67
comparison report      a63bc14a6531e60eb85cecf9da99b4a06d3b4ab95a6d7df26017837ee00e087e
source tree             b12dd3c12e6a093f0a01d804f3bdb3f04de559ef106eaec9f55b5589f4fb1cf5
```

`source tree` bao phủ toàn bộ file trong repository ngoại trừ dữ liệu,
artifact, cache/build, metadata công cụ và chính file trạng thái này.
