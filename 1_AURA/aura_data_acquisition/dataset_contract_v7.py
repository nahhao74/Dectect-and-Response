from __future__ import annotations

import json
import os
import re
import time
import uuid
from dataclasses import asdict, dataclass
from typing import Any, Iterable, Mapping

DATASET_SCHEMA_VERSION = 7
SCENARIO_SCHEMA_VERSION = 1
SIGNAL_CONTRACT_VERSION = "V7"
RUNTIME_MODE_SPEC_VERSION = "V7"
FAILSAFE_POLICY_VERSION = "V7"
SOLVER_VERSION = "BYPASSED_STAGE01_BASELINE"
DEFAULT_CANDIDATE_HASH = "BASELINE_NO_LUT"
DEFAULT_SOLVE_FRAME = "body_flu"
DEFAULT_SOLVE_FRAME_SEMANTICS = "command_component_derivative"

SUPPORTED_SPLITS = {
    "qualification",
    "capability",
    "train",
    "near_boundary_train",
    "observer_train",
    "detector_baseline",
    "detector_train",
    "validation",
    "validation_v2",
    "observer_validation",
    "detector_validation",
    "spectral_pilot",
    "spectral_pilot_dryrun",
    "spectral_development",
    "spectral_development_dryrun",
    "spectral_targeted_supplement",
    "closed_loop_candidate",
    "holdout",
    "stress",
    "recovery_test",
    "failsafe_test",
    "restart_test",
    "timing_test",
    "frame_rotation_test",
    "target_set_change_test",
}

CONTROL_IDENTITY_COLUMNS = [
    "dataset_schema_version",
    "flight_id",
    "session_id",
    "boot_id",
    "source_vehicle",
    "scenario_id",
    "reference_seed",
    "disturbance_seed",
    "vehicle_parameter_seed",
    "candidate_hash",
    "solver_version",
    "runtime_mode_spec_version",
    "failsafe_policy_version",
    "solve_frame",
    "solve_frame_semantics",
]

CAMPAIGN_PAIR_COLUMNS = [
    "campaign_id",
    "pair_id",
    "condition_id",
    "counterfactual_role",
    "repeat_index",
    "disturbance_axis",
    "force_level_n",
    "mission_role",
    "paired_reference_seed",
]

_REQUIRED_SCENARIO_KEYS = {
    "id",
    "seed",
    "reference_seed",
    "disturbance_seed",
    "vehicle_parameter_seed",
    "assignment",
    "command_body_flu",
    "disturbance",
}

_ID_RE = re.compile(r"^[A-Za-z0-9_.:-]+$")


def _clean_id(value: str, *, field: str) -> str:
    cleaned = value.strip()
    if not cleaned:
        raise ValueError(f"{field} must not be empty")
    if not _ID_RE.fullmatch(cleaned):
        raise ValueError(
            f"{field} contains unsupported characters: {cleaned!r}; "
            "use letters, digits, '.', '_', ':', or '-'"
        )
    return cleaned


def _environment_id(name: str, default: str) -> str:
    return _clean_id(os.environ.get(name, default), field=name)


@dataclass(frozen=True)
class RunIdentity:
    """Immutable identity attached to every Stage-01 sample and manifest."""

    dataset_schema_version: int
    flight_id: str
    session_id: str
    boot_id: str
    source_vehicle: str
    candidate_hash: str
    solver_version: str
    runtime_mode_spec_version: str
    failsafe_policy_version: str
    solve_frame: str
    solve_frame_semantics: str

    @classmethod
    def from_environment(
        cls,
        *,
        split: str,
        vehicle: str,
        px4_instance: int,
    ) -> "RunIdentity":
        split_name = str(split).strip().lower()
        if split_name not in SUPPORTED_SPLITS:
            raise ValueError(f"Unsupported dataset split: {split_name}")

        vehicle_name = _clean_id(str(vehicle).strip().upper(), field="vehicle")
        timestamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        nonce = uuid.uuid4().hex[:8]
        default_session = f"{split_name}-{timestamp}-{nonce}"
        session_id = _environment_id("AURA_SESSION_ID", default_session)
        flight_id = _environment_id(
            "AURA_FLIGHT_ID",
            f"{session_id}-{vehicle_name}",
        )
        boot_id = _environment_id(
            "AURA_BOOT_ID",
            f"px4-instance-{int(px4_instance)}",
        )

        return cls(
            dataset_schema_version=DATASET_SCHEMA_VERSION,
            flight_id=flight_id,
            session_id=session_id,
            boot_id=boot_id,
            source_vehicle=vehicle_name,
            candidate_hash=_environment_id(
                "AURA_CANDIDATE_HASH",
                DEFAULT_CANDIDATE_HASH,
            ),
            solver_version=_environment_id(
                "AURA_SOLVER_VERSION",
                SOLVER_VERSION,
            ),
            runtime_mode_spec_version=_environment_id(
                "AURA_RUNTIME_MODE_SPEC_VERSION",
                RUNTIME_MODE_SPEC_VERSION,
            ),
            failsafe_policy_version=_environment_id(
                "AURA_FAILSAFE_POLICY_VERSION",
                FAILSAFE_POLICY_VERSION,
            ),
            solve_frame=_environment_id(
                "AURA_SOLVE_FRAME",
                DEFAULT_SOLVE_FRAME,
            ),
            solve_frame_semantics=_environment_id(
                "AURA_SOLVE_FRAME_SEMANTICS",
                DEFAULT_SOLVE_FRAME_SEMANTICS,
            ),
        )

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def scenario_seed_metadata(scenario: Mapping[str, Any]) -> dict[str, int]:
    """Return explicit split keys; legacy `seed` is only a compatibility fallback."""

    seed = int(scenario.get("seed", 0))
    return {
        "reference_seed": int(scenario.get("reference_seed", seed)),
        "disturbance_seed": int(scenario.get("disturbance_seed", seed)),
        "vehicle_parameter_seed": int(scenario.get("vehicle_parameter_seed", 0)),
    }


def sample_identity_fields(
    identity: RunIdentity,
    scenario: Mapping[str, Any],
) -> dict[str, Any]:
    result = identity.as_dict()
    result["scenario_id"] = str(scenario.get("id", ""))
    result.update(scenario_seed_metadata(scenario))
    return result


def campaign_pair_fields(scenario: Mapping[str, Any]) -> dict[str, Any]:
    """Optional paired-counterfactual identity carried by control/trial rows."""

    return {
        "campaign_id": str(scenario.get("campaign_id", "")),
        "pair_id": str(scenario.get("pair_id", "")),
        "condition_id": str(scenario.get("condition_id", "")),
        "counterfactual_role": str(scenario.get("counterfactual_role", "")),
        "repeat_index": int(scenario.get("repeat_index", 0)),
        "disturbance_axis": str(scenario.get("disturbance_axis", "none")),
        "force_level_n": float(scenario.get("force_level_n", 0.0)),
        "mission_role": str(scenario.get("mission_role", "")),
        "paired_reference_seed": int(
            scenario.get("paired_reference_seed", scenario.get("reference_seed", 0))
        ),
    }


def validate_control_header(columns: Iterable[str]) -> list[str]:
    present = set(columns)
    return [column for column in CONTROL_IDENTITY_COLUMNS if column not in present]


def validate_scenario_document(document: Mapping[str, Any]) -> list[str]:
    errors: list[str] = []
    split = str(document.get("split", "")).strip().lower()
    if split not in SUPPORTED_SPLITS:
        errors.append(f"unsupported split: {split!r}")
    if int(document.get("schema_version", 0)) != SCENARIO_SCHEMA_VERSION:
        errors.append(
            f"scenario schema_version must be {SCENARIO_SCHEMA_VERSION}"
        )
    if int(document.get("dataset_schema_version", 0)) != DATASET_SCHEMA_VERSION:
        errors.append(
            f"dataset_schema_version must be {DATASET_SCHEMA_VERSION}"
        )

    versions = document.get("contract_versions", {})
    expected_versions = {
        "signal_contract": SIGNAL_CONTRACT_VERSION,
        "runtime_mode_spec": RUNTIME_MODE_SPEC_VERSION,
        "failsafe_policy": FAILSAFE_POLICY_VERSION,
        "solver": SOLVER_VERSION,
    }
    if not isinstance(versions, Mapping):
        errors.append("contract_versions must be a mapping")
    else:
        for key, expected in expected_versions.items():
            if str(versions.get(key, "")) != expected:
                errors.append(
                    f"contract_versions.{key} must be {expected!r}"
                )

    scenarios = document.get("scenarios", [])
    if not isinstance(scenarios, list):
        return errors + ["scenarios must be a list"]

    expected_count = int(document.get("expected_scenario_count", len(scenarios)))
    if len(scenarios) != expected_count:
        errors.append(
            f"scenario count mismatch: {len(scenarios)} != {expected_count}"
        )

    seen_ids: set[str] = set()
    key_tuples: set[tuple[int, int, int]] = set()
    for index, scenario in enumerate(scenarios):
        prefix = f"scenarios[{index}]"
        if not isinstance(scenario, Mapping):
            errors.append(f"{prefix} must be a mapping")
            continue
        missing = sorted(_REQUIRED_SCENARIO_KEYS - set(scenario))
        if missing:
            errors.append(f"{prefix} missing keys: {missing}")
            continue
        scenario_id = str(scenario.get("id", ""))
        if not scenario_id:
            errors.append(f"{prefix}.id must not be empty")
        elif scenario_id in seen_ids:
            errors.append(f"duplicate scenario id: {scenario_id}")
        seen_ids.add(scenario_id)

        seeds = scenario_seed_metadata(scenario)
        seed_key = (
            seeds["reference_seed"],
            seeds["disturbance_seed"],
            seeds["vehicle_parameter_seed"],
        )
        if seed_key in key_tuples:
            errors.append(
                f"duplicate split-key seed tuple in {scenario_id}: {seed_key}"
            )
        key_tuples.add(seed_key)

        command = scenario.get("command_body_flu", {})
        try:
            vx = float(command.get("vx_m_s", 0.0))
            vy = float(command.get("vy_m_s", 0.0))
            vz = float(command.get("vz_m_s", 0.0))
            yaw_rate = float(command.get("yaw_rate_rad_s", 0.0))
        except (TypeError, ValueError):
            errors.append(f"{prefix}.command_body_flu contains non-numeric values")
            continue
        if not (-3.0 <= vx <= 3.0):
            errors.append(f"{scenario_id}: vx outside [-3, 3]")
        if not (-2.5 <= vy <= 2.5):
            errors.append(f"{scenario_id}: vy outside [-2.5, 2.5]")
        if (vx * vx + vy * vy) ** 0.5 > (3.0**2 + 2.5**2) ** 0.5 + 1.0e-9:
            errors.append(f"{scenario_id}: horizontal speed norm exceeds 5 m/s")
        if vz != 0.0 or yaw_rate != 0.0:
            errors.append(f"{scenario_id}: Stage-01 requires vz = yaw_rate = 0")

        if split.startswith("detector_"):
            required_pair = set(CAMPAIGN_PAIR_COLUMNS)
            missing_pair = sorted(required_pair - set(scenario))
            if missing_pair:
                errors.append(f"{scenario_id}: missing paired fields {missing_pair}")
            if str(scenario.get("campaign_id", "")) != "DETECTOR_RECOLLECTION_V3_4":
                errors.append(f"{scenario_id}: invalid detector campaign_id")
            if int(scenario.get("paired_reference_seed", -1)) != seeds["reference_seed"]:
                errors.append(f"{scenario_id}: paired_reference_seed mismatch")
            if float(scenario.get("force_level_n", -1.0)) < 0.0:
                errors.append(f"{scenario_id}: force_level_n must be nonnegative")

    if split.startswith("detector_"):
        pair_members: dict[str, list[Mapping[str, Any]]] = {}
        reference_to_pair: dict[int, str] = {}
        for scenario in scenarios:
            pair_id = str(scenario.get("pair_id", ""))
            pair_members.setdefault(pair_id, []).append(scenario)
            reference_seed = int(scenario.get("reference_seed", -1))
            previous = reference_to_pair.setdefault(reference_seed, pair_id)
            if previous != pair_id:
                errors.append(
                    f"reference_seed {reference_seed} spans pairs {previous} and {pair_id}"
                )
        for pair_id, members in pair_members.items():
            references = {
                json.dumps(
                    {
                        "command": item.get("command_body_flu", {}),
                        "profiles": item.get("command_profiles", {}),
                        "control_mode": item.get("control_mode", ""),
                        "mission_role": item.get("mission_role", ""),
                    },
                    sort_keys=True,
                )
                for item in members
            }
            if len(references) != 1:
                errors.append(f"{pair_id}: counterfactual reference identity differs")
            conditions = {str(item.get("condition_id", "")) for item in members}
            if split in {"detector_train", "detector_validation"}:
                required = {"calm", "force_1p2n", "force_1p7n", "force_2p2n"}
                if not required.issubset(conditions):
                    errors.append(f"{pair_id}: missing core conditions {sorted(required-conditions)}")
            elif split == "detector_baseline":
                required = {"calm_repeat_0", "calm_repeat_1", "vibration_only"}
                if conditions != required:
                    errors.append(f"{pair_id}: invalid baseline conditions {sorted(conditions)}")

    return errors
