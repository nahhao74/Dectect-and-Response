# Pre-MPC/MLP Sparrow 4013 baseline

This file preserves the last validated summary before old generated data and
reports were removed. The complete recoverable snapshot is stored outside the
repository as:

- `Detect_and_Respond_Module_pre_mpc_mlp_sparrow4013_20260730.zip`
- SHA-256: `acd5df3233531176b5ecc3c8b5cdaaa28ebb152b137f0afe3ebc52807df238a8`

## Simulation contract

- PX4 Gazebo airframe: `4013_gz_sparrow_6cam`
- Vehicle mass: 2.3 kg
- Public velocity convention: `+vx` forward along the nose, `+vy` left
- Strong-wind validation campaign: `strong_wind_sparrow4013_visual_02`
- Tested force range: approximately 5-16.7 N

## Last validated response

| Metric | Baseline | Pipeline | Result |
|---|---:|---:|---:|
| Moving velocity RMS error | 0.7972 m/s | 0.5320 m/s | 33.26% lower, 16/18 wins |
| Peak velocity error | 1.4835 m/s | 1.0415 m/s | 17/18 wins |
| Velocity-error IAE | 4.9713 m | 3.0304 m | 17/18 wins |
| Overshoot | 0.5849 m/s | 0.6209 m/s | 7/18 wins; regression remains |
| Settling time | 3.2600 s | 3.2734 s | only 3 valid cases |
| Acceleration jitter RMS | 0.04934 m/s^2 | 0.07961 m/s^2 | 1/18 wins; 61% higher |

Moving RMS improvement by commanded axes:

- `vx`: 36.93%, 6/6 wins
- `vy`: 35.55%, 4/6 wins
- `vx_vy`: 28.65%, 6/6 wins

Active-window improvement by disturbance class:

- gust: 22.06%
- ramp: 41.11%
- steady: 35.73%

## Frozen controller settings

The source-of-truth values remain in `config/pipeline_runtime.yaml`. At this
checkpoint AEGIS used a 2.5 m/s^2 compensation cap, moving gain 1.2, fast gain
0.4, confidence exponent 0.25, velocity PID gains `P=0.8`, `I=0.2`, `D=0.05`,
integral limit 0.6, derivative time constant 0.15 s, rise/fall limits 5/10
m/s^3, and output filter alpha 0.6.

## Known limits and next phase

The current pipeline substantially lowers velocity error but increases
acceleration jitter and does not consistently improve overshoot. New data must
be collected and every fitted model regenerated on the corrected Sparrow 4013
model. The planned next phase is an offline MPC teacher followed by a bounded
MLP policy/residual; no MPC or MLP implementation is included in this frozen
baseline.
