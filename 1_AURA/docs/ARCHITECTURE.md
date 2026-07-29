# AURA — Current Pipeline Architecture, Status and Recovery Plan

Last updated: 2026-07-24

This document describes the current implementation in `1_AURA/`. It is the
working source of truth for the implemented pipeline, its verified results,
the detector failures still under investigation, and the next acceptance
steps. Requirements remain authoritative for final acceptance.

## 1. Current status

| Pipeline component | Status | Evidence |
|---|---|---|
| Simulation battery handling | PASS | Battery failsafe removed from the collection experiment; battery is not a model feature |
| Full data collection | PASS | `data/raw/aura_full_no_battery_01` |
| Published dataset | PASS | `data/current` |
| VAR/VARX training | PASS | `artifacts/current/reports/varx_training_report.json` |
| VAR/VARX validation | PASS | `artifacts/current/reports/varx_validation_report.json` |
| VAR/VARX sealed test | PASS | `artifacts/current/reports/varx_test_report.json` |
| Detector unit tests before rollout change | PASS | 21 tests passed |
| Detector baseline | FAIL | `artifacts/current/reports/detector_baseline_report.json` |
| MOVING 20-sample rollout change | PENDING VERIFICATION | Implemented in source; operator test/build/tune not yet completed |
| AURA acceptance | NOT COMPLETE | Detector and later validation stages have not passed |

Data Acquisition passing does not mean AURA is complete. AURA is accepted
only after predictor, residual detector, runtime, robustness and integration
gates all pass.

## 2. End-to-end pipeline

```text
PX4 + Gazebo simulation
        |
        | 100 Hz control/state, native IMU, commands, actuator telemetry
        v
Data collector for UAV A and UAV B
        |
        | immutable raw campaign
        v
data/raw/aura_full_no_battery_01
        |
        | merge + derive labels + quality validation + atomic publication
        v
data/current/{train,validation,test}
        |
        | command-based Mode Manager
        +---------------------------+
        |                           |
        v                           v
      HOVER                       MOVING
      VAR(12)                     VARX(12,4)
        |                           |
        | one-step prediction       | causal 20-sample rollout prediction
        +-------------+-------------+
                      |
                      | measured velocity - predicted nominal velocity
                      v
               two-axis residual
                      |
                      | nominal-train whitening
                      v
        Mahalanobis + two-sided residual CUSUM
                      |
          +-----------+-----------+
          |                       |
          v                       v
 acceleration support      persistent evidence
                             HOVER: attitude-setpoint effort shift
                             MOVING: controller acceleration minus command
          |                       |
          +-----------+-----------+
                      |
                      v
             alarm latch + clear hysteresis
                      |
                      v
       validation selection -> sealed test -> PASS/FAIL report
```

The MOVING rollout shown above is the current source implementation, but it
has not yet been operator-verified. The last completed report still describes
the earlier one-step MOVING detector.

## 3. Data acquisition and battery scope

The experiment is simulation-only and does not evaluate battery behaviour.
The simulated battery is kept from reaching the PX4 low-battery failsafe so a
long collection campaign is not aborted. Battery telemetry may still exist in
PX4, but battery state is not used by the AURA feature contract, predictor or
detector.

Collection flow:

```text
performance profile snapshot/set
              ↓
CPU topology → per-process affinity supervisor
              ↓
Sparrow 6CAM A + Sparrow 6CAM B in parallel
              ↓
local AURA PX4 collector
              ↓
online quality watchdog + bounded process output + disk guard
              ↓
immutable data/raw/<campaign>/<stage>/{A,B}
              ↓
streaming gzip merge
              ↓
candidate dataset validation
              ↓
atomic replacement of data/current only after required gates pass
              ↓
restore original system power profile
```

Raw accelerometer and gyroscope samples are retained. Vibration classes,
vibration scenarios and battery features are not part of the current AURA
wind detector.

## 4. Dataset contracts

`aura_data_acquisition/dataset_merge.py` derives the detector labels:

- A disturbance becomes active when injected horizontal force is at least
  `0.05 N` and the disturbance envelope gain is above `0.01`.
- The same `0.05 N` boundary separates `calm` from `weak`, preventing an
  active sample from also being labelled calm.
- Mode labels are derived from control state, while runtime mode selection is
  performed independently by the command-based Mode Manager.
- A row is usable only during supported phases, with fresh actuator telemetry
  and without hard allocator saturation.
- Invalid values, timestamp gaps above `30 ms`, stale telemetry and saturation
  split detector sequences.

Detector events are evaluated globally by `(source_vehicle, scenario_id)`.
This prevents one physical disturbance from being counted multiple times when
the Mode Manager divides it into HOVER and MOVING segments.

## 5. Mode Manager

Current configuration in `config/model.yaml`:

| Parameter | Value |
|---|---:|
| HOVER maximum command speed | `0.2 m/s` |
| MOVING minimum command speed | `0.3 m/s` |
| Enter confirmation | 2 samples |
| Exit confirmation | 3 samples |
| Startup mode | HOVER |

Mode selection uses velocity commands, not scenario labels. A mode change
flushes the active detector segment. The detector waits one second after mode
entry before emitting samples.

## 6. Nominal predictor

Two predictors are trained only from nominal training stages:

| Mode | Model | Selected configuration | Validation RMSE | Test RMSE |
|---|---|---|---:|---:|
| HOVER | MIMO VAR | `na=12`, `nb=0`, ridge `0.1` | `0.000423 m/s` | `0.000398 m/s` |
| MOVING | MIMO VARX | `na=12`, `nb=4`, ridge `0.0` | `0.000952 m/s` | `0.000968 m/s` |

Training uses ridge/least-squares candidates and checks design rank,
condition number, spectral radius, one-step RMSE, free-run RMSE and residual
autocorrelation. Validation selects the model. Test evaluation loads frozen
artifacts without retraining.

Predictor PASS only confirms nominal prediction quality. It does not prove
that wind and nominal residual distributions are sufficiently separable for
the detector.

## 7. Residual and evidence generation

### 7.1 HOVER

- Predictor residual: one-step measured velocity minus VAR prediction.
- Fast effort-change evidence: one-sample attitude-setpoint roll/pitch change,
  whitened from nominal HOVER data outside reference transitions. The fast
  effort branch is disabled while `reference_transition_active` is true.
- Persistent evidence: attitude-setpoint roll/pitch relative to a causal
  per-segment baseline.
- Additional report-only diagnostics include measured attitude shift,
  acceleration, command acceleration, position error, velocity error,
  control effort and controller acceleration.

### 7.2 MOVING

The previous implementation waited for 20 history samples but still performed
only one `model.predict(...)` call. That was not a 20-step rollout.

The current source now performs a causal rolling prediction:

1. Start from measured state history before the 20-sample window.
2. Replay already-observed commands through the frozen MOVING VARX model.
3. Feed each prediction back as the next prediction history.
4. Compare the final prediction with the current measured velocity.

This creates a true accumulated 20-sample MOVING residual without future
commands or non-causal data. Its effectiveness is not yet verified.

MOVING persistent evidence remains controller acceleration minus command
acceleration. Current diagnostics show that this evidence is weak and it is
not enabled by the selected detector configuration.

### 7.3 Whitening

Residual, acceleration and persistent channels are whitened separately using
mean and covariance fitted only on nominal train data. Validation selects
detector settings. The existing test split is now a development holdout
because its results have been inspected during architecture iteration.

## 8. Detector runtime logic

For every sample, the detector computes:

- squared Mahalanobis residual score;
- squared instantaneous HOVER effort-change score;
- two-sided clipped residual CUSUM;
- optional leaky persistent-evidence CUSUM;
- whitened acceleration support;
- command-transition scaling.

An alarm can be triggered by:

```text
residual score >= high threshold
OR HOVER effort-change score >= high threshold
OR residual CUSUM >= CUSUM threshold
OR enabled persistent CUSUM >= persistent threshold
OR two low-threshold exceedances in three samples with supporting evidence
```

Once triggered, the alarm is latched. It clears after ten consecutive samples
with low residual and low CUSUM evidence.

## 9. Offline tuning policy

Calibration and selection are separated:

```text
nominal train
    → whitening and candidate threshold calibration
validation
    → choose candidate under unchanged acceptance gates
sealed test
    → final independent evaluation
```

Current candidate grid includes:

- residual low and high thresholds from nominal quantiles;
- CUSUM `kappa` and clipping candidates;
- residual CUSUM thresholds from nominal `p99`, `p99.9` and maximum;
- acceleration thresholds from nominal quantiles;
- transition scaling;
- HOVER fast effort-change thresholds from nominal `p99.9` and maximum;
- HOVER persistent CUSUM locked enabled with threshold quantiles.

Candidate metrics are evaluated by at most four forked worker processes.
Every worker calls the same hard detector and evaluator on the same full-rate
sequences. Candidate order is preserved, so parallel execution changes wall
time but not candidate coverage, metrics or selection semantics.

HOVER can be tuned independently with `--mode HOVER`. Candidate selection
applies every acceptance gate simultaneously and then follows:

```text
full acceptance PASS candidates
    → minimum median gust latency, then P95 latency and F1
no PASS candidate
    → diagnostic minimum constraint violation; report remains FAIL
```

Diagnostic candidates are never promoted as passing configurations.

The first HOVER-only fast-effort run exposed a calibration contamination:
runtime HOVER fragments inside `02_moving_nominal` contributed commanded
reference-transition spikes. Their maximum whitened effort-change score was
`2267.31`, versus `119.46` for pure `01_hover_nominal`. Excluding explicit
reference transitions from this branch's calibration reduces the current
combined nominal maximum to `376.20` and p99.9 to `65.47`; no raw samples are
deleted.

## 10. Acceptance gates

The current gates in `config/model.yaml` are unchanged:

| Gate | Requirement |
|---|---:|
| False alarms | `< 6/hour` |
| Event recall | `>= 0.80` |
| Gust recall | `>= 0.80` |
| Median gust latency | `<= 20 ms` |
| Precision | `>= 0.80` |
| Sample recall | `>= 0.80` |
| F1 | `>= 0.80` |
| Missed strong events | `0` |

These gates must not be relaxed merely to produce a PASS report.

## 11. Detector investigation history

### 11.1 Initial max-calibrated detector

The tuner selected very conservative thresholds:

| Split | Event recall | Gust recall | False alarms/hour |
|---|---:|---:|---:|
| Validation | `0.1875` | `0.25` | `0.0` |
| Test | `0.125` | `0.375` | `0.0` |

The detector was quiet but missed most disturbances.

### 11.2 Relaxed candidate selection without safety tier

Allowing non-zero false alarms exposed the opposite side of the trade-off:

| Split | Event recall | Gust recall | False alarms/hour |
|---|---:|---:|---:|
| Validation | `0.625` | `0.5625` | `34.99` |
| Test | `0.479` | `0.50` | `62.62` |

Recall improved, but the selected configuration was unsafe.

### 11.3 Safety-tier selector

Restricting fallback selection to the validation false-alarm budget produced:

| Split | Event recall | Gust recall | False alarms/hour |
|---|---:|---:|---:|
| Validation | `0.3125` | `0.3125` | `4.37` |
| Test | `0.25` | `0.375` | `6.26` |

This verified the selector fix but exposed insufficient recall.

### 11.4 CUSUM and persistent-threshold grid

The latest completed report, before the MOVING rollout change, produced:

| Split | Event recall | Gust recall | False alarms/hour | F1 |
|---|---:|---:|---:|---:|
| Validation | `0.4219` | `0.375` | `4.37` | `0.444` |
| Test | `0.375` | `0.375` | `12.52` | `0.380` |

Mode-specific sealed-test results:

| Mode | Event recall | Gust recall | False alarms/hour | Missed strong |
|---|---:|---:|---:|---:|
| HOVER | `0.50` | `0.50` | `15.23` | 3 |
| MOVING | `0.130` | `0.143` | `0.0` | 5 |

HOVER selected persistent CUSUM and detected more events, but did not
generalize within the false-alarm budget. MOVING remained too insensitive.
This result exhausts threshold-only tuning for the one-step architecture.

## 12. Problems still open

### 12.1 MOVING evidence structure

The completed report used one-step MOVING residuals and achieved only `0.13`
test event recall. A real 20-sample rollout is now implemented to increase
accumulated model mismatch, but it must be measured before any conclusion.

### 12.2 HOVER recall versus false alarms

HOVER persistent evidence improves recall but raises test false alarms above
the allowed budget. More threshold searches over the same signal are not
justified. If MOVING rollout verification completes and HOVER still fails,
HOVER evidence must be evaluated separately instead of changing both modes.

### 12.3 Validation-to-test generalization

Several selected configurations satisfy the validation false-alarm budget but
exceed it on the development holdout. This indicates an operating-profile
distribution difference or evidence instability. This split has been
inspected repeatedly and is no longer a sealed final test.

### 12.4 Gust latency

Observed median gust latency remains roughly `80–1150 ms`, far above the
`20 ms` gate. CUSUM is expected to handle persistent wind, while the fast
Mahalanobis path must handle gusts. A structure that improves slow CUSUM
recall but cannot activate the fast path will still fail acceptance.

## 13. Resolution sequence

The next steps are intentionally gated:

1. Run HOVER fast-branch ablation with `--mode HOVER --fast-ablation`.
   Residual and effort-change score traces are built once; every unique
   validation score is a threshold candidate. False-alarm and event counts
   are swept vectorially, then only the `1/2/4/6 FA/hour` operating points
   are replayed fully on validation and development holdout.
2. Add persistent CUSUM trace ablation only after the fast evidence report is
   understood; do not run another full Cartesian grid.
3. Pareto-prune each branch and fuse only the retained candidates.
4. If validation and development holdout pass every gate, freeze HOVER.
5. Only then redesign and tune MOVING without changing frozen HOVER.
6. Use a small unseen final scenario set for the final independent check.
7. Differentiable/offline learned tuning is deferred until the hard detector
   architecture passes replay acceptance. There is no online self-update.

## 14. Operator verification command

The operator runs compute-heavy commands. This command creates no debug log;
the detector command writes only its required report artifact.

```bash
cd /home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/1_AURA
source /opt/ros/jazzy/setup.bash

python3 -m pytest -q tests/test_detector.py
AURA_TEST_CODE=$?
echo "AURA_TEST_EXIT=$AURA_TEST_CODE"

if [ "$AURA_TEST_CODE" -eq 0 ]; then
  cd /home/nahhao74/px4_ros2_ws
  colcon build --symlink-install --packages-select aura_data_acquisition
  AURA_BUILD_CODE=$?
  echo "AURA_BUILD_EXIT=$AURA_BUILD_CODE"

  if [ "$AURA_BUILD_CODE" -eq 0 ]; then
    source install/setup.bash
    ros2 run aura_data_acquisition aura_tune_detector \
      --dataset-root /home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/1_AURA/data/current \
      --artifacts-dir /home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/1_AURA/artifacts/current \
      --report /home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/1_AURA/artifacts/current/reports/detector_baseline_report.json \
      --model-config /home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/1_AURA/config/model.yaml \
      >/dev/null
    echo "AURA_TUNE_EXIT=$?"
  fi
fi

true
```

The stale workspace warning for `px4_lut_uav` is currently non-blocking when
the AURA package builds and the detector command starts normally.

## 15. Definition of detector completion

The detector is complete only when all of the following are true:

- unit and integration tests pass;
- validation passes every unchanged detector gate;
- sealed test passes every unchanged detector gate;
- no strong disturbance is missed;
- HOVER and MOVING mode reports both pass;
- artifact hashes match the current dataset and configuration;
- runtime at 100 Hz meets its deadline;
- replay/SITL robustness and later Python/C++ parity checks pass;
- only then may the detector artifact be treated as ready for WISE/AEGIS.

Until those conditions hold, `AURA_DETECTOR_BASELINE_FAIL` is an expected and
useful result, not a command failure.
