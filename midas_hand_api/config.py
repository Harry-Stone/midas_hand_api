"""Configuration objects for the Midas hand Dynamixel API."""

from __future__ import annotations

import pathlib
from dataclasses import dataclass, field, replace
from math import pi
from typing import Mapping, Optional, Sequence, Tuple, Union

import numpy as np
import yaml  # pyyaml

from .actuators import control_table as ct


DEFAULT_MOTOR_IDS = tuple(range(0, 13))
LEFT_MOUNT = "horns_out_fixed_base_v1"
# Relative to the original logical coordinates, indexed by physical bus ID.
# The thumb base and three abduction drives keep their mirrored shaft frames.
LEFT_SIGNS = (1, 1, -1, -1, 1, 1, -1, 1, 1, -1, 1, 1, -1)
DEFAULT_DYNAMIXEL_BAUDRATE = 4_000_000

# Default path for persisting hand calibration across sessions.
# Lives in the user's home directory so it survives pip upgrades and
# is never inside the git working tree.
DEFAULT_CONFIG_PATH: pathlib.Path = pathlib.Path.home() / ".midas_hand" / "config.yaml"


def default_config_path(side: str = "right") -> pathlib.Path:
    """Keep legacy right-hand calibration separate from the mirrored hand."""
    if side.lower() == "right":
        return DEFAULT_CONFIG_PATH
    if side.lower() == "left":
        return DEFAULT_CONFIG_PATH.with_name("config_left_horns_out.yaml")
    raise ValueError(f"Expected left or right, got {side!r}")


def _check_side(data, side):
    # Untagged calibrations predate support for the left hand.
    saved = str(data.get("side", "right")).lower()
    if saved == side == "left" and data.get("mount") != LEFT_MOUNT:
        raise ValueError(f"Left calibration requires mount {LEFT_MOUNT}. Verify signs and rehome.")
    if saved != side:
        raise ValueError(f"Cannot use {saved} calibration for the {side} hand")


# Indices into the 16-DOF joint-space array where passive DIP joints sit.
# Layout: thumb(0-3), index(4,DIP@5,6,7), middle(8,DIP@9,10,11), ring(12,DIP@13,14,15).
DEFAULT_PASSIVE_JOINT_INDICES: Tuple[int, ...] = (5, 9, 13)

# 0-indexed positions in the 13-motor array for the PIP motors that drive each
# passive DIP (same order as DEFAULT_PASSIVE_JOINT_INDICES).
# Motor IDs 4, 7, 10 (index/middle/ring PIP) sit at array positions 4, 7, 10.
DEFAULT_PIP_MOTOR_INDICES: Tuple[int, ...] = (4, 7, 10)
_MOTOR_VALUE_FIELDS = (
    "home_offsets",
    "joint_signs",
    "joint_lower_limits",
    "joint_upper_limits",
)


def _repeat(value: float, n: int) -> Tuple[float, ...]:
    return tuple(value for _ in range(n))


def _coerce_motor_values(
    values: Union[Sequence[float], Mapping[Union[int, str], float]],
    motor_ids: Sequence[int],
    name: str,
) -> Tuple[float, ...]:
    """Return motor-indexed values ordered to match ``motor_ids``.

    Saved configs may store calibration fields as ``{motor_id: value}`` for
    robustness. Runtime math uses tuples/arrays aligned with ``motor_ids``.
    """

    if isinstance(values, Mapping):
        ordered = []
        for motor_id in motor_ids:
            if motor_id in values:
                ordered.append(float(values[motor_id]))
            elif str(motor_id) in values:
                ordered.append(float(values[str(motor_id)]))
            else:
                raise ValueError(f"{name} is missing value for motor ID {motor_id}")
        return tuple(ordered)

    values_tuple = tuple(float(value) for value in values)
    if len(values_tuple) == len(motor_ids):
        return values_tuple
    if len(values_tuple) == len(DEFAULT_MOTOR_IDS):
        default_index_by_id = {
            motor_id: index for index, motor_id in enumerate(DEFAULT_MOTOR_IDS)
        }
        if all(motor_id in default_index_by_id for motor_id in motor_ids):
            return tuple(
                values_tuple[default_index_by_id[motor_id]]
                for motor_id in motor_ids
            )
        if len(set(values_tuple)) == 1:
            return tuple(values_tuple[0] for _ in motor_ids)
    return values_tuple


def _motor_value_map(
    motor_ids: Sequence[int], values: Sequence[float]
) -> dict[int, float]:
    return {int(motor_id): float(value) for motor_id, value in zip(motor_ids, values)}


def _lookup_motor_value(
    values: Mapping[Union[int, str], float],
    motor_id: int,
    name: str,
) -> float:
    if motor_id in values:
        return float(values[motor_id])
    key = str(motor_id)
    if key in values:
        return float(values[key])
    raise ValueError(f"{name} is missing value for motor ID {motor_id}")


def _filtered_passive_topology(
    source_n_motors: int,
    source_passive_joint_indices: Sequence[int],
    source_pip_motor_indices: Sequence[int],
    selected_motor_indices: Sequence[int],
) -> tuple[tuple[int, ...], tuple[int, ...]]:
    selected_old_to_new = {
        old_index: new_index
        for new_index, old_index in enumerate(selected_motor_indices)
    }
    passive_by_dof = dict(zip(source_passive_joint_indices, source_pip_motor_indices))

    passive_joint_indices = []
    pip_motor_indices = []
    motor_index = 0
    filtered_dof_index = 0
    for dof_index in range(source_n_motors + len(source_passive_joint_indices)):
        if dof_index in passive_by_dof:
            pip_motor_index = passive_by_dof[dof_index]
            if pip_motor_index in selected_old_to_new:
                passive_joint_indices.append(filtered_dof_index)
                pip_motor_indices.append(selected_old_to_new[pip_motor_index])
                filtered_dof_index += 1
        else:
            if motor_index in selected_old_to_new:
                filtered_dof_index += 1
            motor_index += 1

    return tuple(passive_joint_indices), tuple(pip_motor_indices)


@dataclass(frozen=True)
class HandConfig:
    """Runtime configuration for the Midas Dynamixel hand.

    Actuator model constants are fixed for the XM335-T323-T motors used by this
    hand. This object keeps runtime connection settings and hand calibration.
    """

    motor_ids: Tuple[int, ...] = DEFAULT_MOTOR_IDS
    port: Optional[str] = None
    baudrate: int = DEFAULT_DYNAMIXEL_BAUDRATE

    # Topology: passive joints and their driving PIP motors.
    # passive_joint_indices: positions in the full n_dof joint array where
    #   passive (linkage-driven) DIP joints are inserted.
    # pip_motor_indices: index into the motor array for the PIP joint that
    #   drives each corresponding passive DIP (same order).
    passive_joint_indices: Tuple[int, ...] = DEFAULT_PASSIVE_JOINT_INDICES
    pip_motor_indices: Tuple[int, ...] = DEFAULT_PIP_MOTOR_INDICES

    position_p_gain: int = 800
    position_i_gain: int = 0
    position_d_gain: int = 500
    goal_current_limit: int = 600
    operating_mode: int = ct.OPERATING_MODE_CURRENT_BASED_POSITION

    home_offsets: Sequence[float] = field(
        default_factory=lambda: _repeat(0.0, len(DEFAULT_MOTOR_IDS))
    )
    joint_signs: Optional[Sequence[float]] = None
    joint_lower_limits: Sequence[float] = field(
        default_factory=lambda: _repeat(-pi, len(DEFAULT_MOTOR_IDS))
    )
    joint_upper_limits: Sequence[float] = field(
        default_factory=lambda: _repeat(pi, len(DEFAULT_MOTOR_IDS))
    )

    side: str = "right"
    calibration_path: Optional[pathlib.Path] = None

    @property
    def config_path(self) -> pathlib.Path:
        return self.calibration_path or default_config_path(self.side)

    def __post_init__(self) -> None:
        side = self.side.lower()
        default_config_path(side)
        object.__setattr__(self, "side", side)
        if self.calibration_path is not None:
            object.__setattr__(self, "calibration_path", pathlib.Path(self.calibration_path).expanduser())
        motor_ids = tuple(int(motor_id) for motor_id in self.motor_ids)
        object.__setattr__(self, "motor_ids", motor_ids)
        if self.joint_signs is None:
            if side == "left" and not set(motor_ids).issubset(DEFAULT_MOTOR_IDS):
                raise ValueError("Nonstandard left motor IDs require explicit joint_signs")
            signs = tuple(LEFT_SIGNS[i] if side == "left" else 1 for i in motor_ids)
            object.__setattr__(self, "joint_signs", signs)
        if (
            tuple(self.passive_joint_indices) == DEFAULT_PASSIVE_JOINT_INDICES
            and tuple(self.pip_motor_indices) == DEFAULT_PIP_MOTOR_INDICES
        ):
            selected_default_indices = [
                DEFAULT_MOTOR_IDS.index(motor_id)
                for motor_id in motor_ids
                if motor_id in DEFAULT_MOTOR_IDS
            ]
            passive_joint_indices, pip_motor_indices = _filtered_passive_topology(
                len(DEFAULT_MOTOR_IDS),
                DEFAULT_PASSIVE_JOINT_INDICES,
                DEFAULT_PIP_MOTOR_INDICES,
                selected_default_indices,
            )
            object.__setattr__(self, "passive_joint_indices", passive_joint_indices)
            object.__setattr__(self, "pip_motor_indices", pip_motor_indices)
        for name in _MOTOR_VALUE_FIELDS:
            object.__setattr__(
                self,
                name,
                _coerce_motor_values(getattr(self, name), motor_ids, name),
            )

    @property
    def n_motors(self) -> int:
        """Number of active motors (= len(motor_ids))."""
        return len(self.motor_ids)

    @property
    def n_dof(self) -> int:
        """Total joint-space DOF, including passive linkage joints."""
        return self.n_motors + len(self.passive_joint_indices)

    @property
    def position_scale(self) -> float:
        """Radians per encoder count."""

        return ct.XM335_T323_POSITION_UNIT_RAD

    @property
    def velocity_scale(self) -> float:
        """Radians/sec per raw velocity unit."""

        return ct.XM335_T323_VELOCITY_UNIT_RAD_S

    @property
    def current_unit_ma(self) -> float:
        """mA per raw current unit."""

        return ct.XM335_T323_CURRENT_UNIT_MA

    @property
    def home_offsets_array(self) -> np.ndarray:
        return np.asarray(self.home_offsets, dtype=np.float64)

    @property
    def joint_signs_array(self) -> np.ndarray:
        return np.asarray(self.joint_signs, dtype=np.float64)

    @property
    def joint_lower_limits_array(self) -> np.ndarray:
        return np.asarray(self.joint_lower_limits, dtype=np.float64)

    @property
    def joint_upper_limits_array(self) -> np.ndarray:
        return np.asarray(self.joint_upper_limits, dtype=np.float64)

    def validate(self) -> None:
        n = len(self.motor_ids)
        motor_fields = {
            name: getattr(self, name)
            for name in _MOTOR_VALUE_FIELDS
        }
        for name, values in motor_fields.items():
            if len(values) != n:
                raise ValueError(
                    f"{name} must have {n} values (one per motor), got {len(values)}"
                )
        if not np.isin(self.joint_signs_array, (-1, 1)).all():
            raise ValueError("joint_signs must be +1 or -1 for each motor")
        if not all(np.isfinite(getattr(self, key)).all() for key in _MOTOR_VALUE_FIELDS):
            raise ValueError("Calibration must be finite")
        if np.any(self.joint_lower_limits_array > self.joint_upper_limits_array):
            raise ValueError("Invalid joint limits")
        if len(self.passive_joint_indices) != len(self.pip_motor_indices):
            raise ValueError(
                "passive_joint_indices and pip_motor_indices must have the same length"
            )
        for idx in self.pip_motor_indices:
            if idx >= n:
                raise ValueError(
                    "pip_motor_indices contains "
                    f"{idx}, but only {n} motors are configured"
                )
        if self.goal_current_limit > ct.XM335_T323_MAX_CURRENT_LIMIT:
            raise ValueError(
                "goal_current_limit must be <= "
                f"{ct.XM335_T323_MAX_CURRENT_LIMIT} for XM335-T323-T"
            )

    @classmethod
    def xm335_t323(
        cls,
        motor_ids: Tuple[int, ...] = DEFAULT_MOTOR_IDS,
        port: Optional[str] = None,
        baudrate: int = DEFAULT_DYNAMIXEL_BAUDRATE,
        **overrides,
    ) -> "HandConfig":
        """Backward-compatible constructor; ``HandConfig()`` is XM335-only."""

        for key in (
            "motor_model",
            "expected_model_number",
            "max_goal_current_limit",
            "counts_per_rev",
            "velocity_unit_rpm",
            "current_unit_ma",
        ):
            overrides.pop(key, None)
        values = {
            "motor_ids": motor_ids,
            "port": port,
            "baudrate": baudrate,
        }
        values.update(overrides)
        return cls(**values)

    def subset(self, motor_ids: Sequence[int]) -> "HandConfig":
        """Return this config narrowed to ``motor_ids`` while preserving calibration."""

        requested_ids = set(int(motor_id) for motor_id in motor_ids)
        selected_ids = tuple(
            motor_id for motor_id in self.motor_ids if motor_id in requested_ids
        )
        selected_indices = [
            index
            for index, motor_id in enumerate(self.motor_ids)
            if motor_id in requested_ids
        ]
        if len(selected_ids) != len(requested_ids):
            missing = sorted(requested_ids - set(selected_ids))
            raise ValueError(f"Cannot subset config for unknown motor IDs: {missing}")

        def select(values):
            return tuple(values[index] for index in selected_indices)

        passive_joint_indices, pip_motor_indices = _filtered_passive_topology(
            self.n_motors,
            self.passive_joint_indices,
            self.pip_motor_indices,
            selected_indices,
        )
        return replace(
            self,
            motor_ids=selected_ids,
            passive_joint_indices=passive_joint_indices,
            pip_motor_indices=pip_motor_indices,
            **{name: select(getattr(self, name)) for name in _MOTOR_VALUE_FIELDS},
        )

    def checked_output_path(self, path) -> pathlib.Path:
        path = pathlib.Path(path).expanduser() if path is not None else self.config_path
        other = "left" if self.side == "right" else "right"
        if path.resolve() == default_config_path(other).resolve():
            raise ValueError(f"Reserved {other} calibration path: {path}")
        if path.exists():
            _check_side(yaml.safe_load(path.read_text()) or {}, self.side)
        return path

    def save(self, path: Optional[Union[str, pathlib.Path]] = None) -> None:
        """Save calibration to the selected hand’s YAML file.

        The YAML intentionally stores only hand-specific calibration values.
        Controller gains, current limits, model constants, and baudrate live in
        code defaults and can be overridden explicitly at runtime.
        """
        path = self.checked_output_path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        data = {
            "side": self.side,
            "motor_ids": list(self.motor_ids),
            "home_offsets": _motor_value_map(self.motor_ids, self.home_offsets),
            "joint_signs": _motor_value_map(self.motor_ids, self.joint_signs),
            "joint_lower_limits": _motor_value_map(
                self.motor_ids, self.joint_lower_limits
            ),
            "joint_upper_limits": _motor_value_map(
                self.motor_ids, self.joint_upper_limits
            ),
        }
        if self.side == "left":
            data["mount"] = LEFT_MOUNT
        with open(path, "w") as f:
            yaml.dump(data, f, default_flow_style=False, sort_keys=False)

    def save_merged_offsets(
        self,
        motor_indices: Sequence[int],
        path: Optional[Union[str, pathlib.Path]] = None,
    ) -> None:
        """Merge selected home offsets into the saved calibration YAML.

        Homing may be run on only part of the hand. This method preserves
        existing calibration entries for other motors, updates/replaces only
        the successfully homed motor IDs, and drops stale runtime tuning fields.
        """

        path = self.checked_output_path(path)
        if path.exists():
            with open(path) as f:
                data = yaml.safe_load(f) or {}
        else:
            data = {}

        saved_motor_ids = [int(motor_id) for motor_id in data.get("motor_ids", [])]
        existing_ids = list(saved_motor_ids)
        for motor_id in self.motor_ids:
            if int(motor_id) not in existing_ids:
                existing_ids.append(int(motor_id))

        if set(existing_ids) == set(DEFAULT_MOTOR_IDS):
            existing_ids = list(DEFAULT_MOTOR_IDS)
        merged_data = {"side": self.side, "motor_ids": existing_ids}
        if self.side == "left":
            merged_data["mount"] = LEFT_MOUNT

        for key in _MOTOR_VALUE_FIELDS:
            values = getattr(self, key)
            existing = data.get(key, {})
            if isinstance(existing, list):
                existing = {
                    int(motor_id): float(value)
                    for motor_id, value in zip(saved_motor_ids, existing)
                }
            else:
                existing = {
                    int(motor_id): float(value)
                    for motor_id, value in existing.items()
                }

            if key == "home_offsets":
                indices_to_write = motor_indices
                for index in indices_to_write:
                    existing[int(self.motor_ids[index])] = float(values[index])
            else:
                for index, motor_id in enumerate(self.motor_ids):
                    existing.setdefault(int(motor_id), float(values[index]))
            merged_data[key] = existing

        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w") as f:
            yaml.dump(merged_data, f, default_flow_style=False, sort_keys=False)

    @classmethod
    def for_motion(
        cls, *, side: str = "right", port: Optional[str] = None,
        path: Optional[Union[str, pathlib.Path]] = None, paired: bool = False,
    ) -> "HandConfig":
        """Preserve single-right defaults and require calibration for left or paired motion."""
        side = side.lower()
        default_path = default_config_path(side)
        strict = paired or side == "left"
        if strict and (not port or not port.strip()):
            raise ValueError(f"An explicit port is required for {side}")
        if strict or path is not None or default_path.exists():
            config = cls.load(path, side=side, require_calibrated=strict)
            return replace(config, port=port)
        return cls.xm335_t323(port=port)

    def for_homing(self, *, use_saved_ids: bool = False) -> "HandConfig":
        """Use saved signs and limits even when only some motors were homed."""
        path = self.checked_output_path(None)
        if not path.exists():
            return self
        data = yaml.safe_load(path.read_text()) or {}
        saved_ids = data.get("motor_ids", DEFAULT_MOTOR_IDS)
        base = self.subset(saved_ids) if use_saved_ids else self
        updates = {}
        for key in _MOTOR_VALUE_FIELDS:
            values = data.get(key, {})
            if isinstance(values, list):
                if len(values) != len(saved_ids):
                    raise ValueError(f"Invalid {key} length")
                values = dict(zip(saved_ids, values))
            merged = _motor_value_map(base.motor_ids, getattr(base, key))
            merged.update({int(k): float(v) for k, v in values.items()})
            updates[key] = merged
        config = replace(base, **updates)
        config.validate()
        return config

    @classmethod
    def load(
        cls, path: Optional[Union[str, pathlib.Path]] = None, *, side: str = "right",
        require_calibrated: bool = False,
    ) -> "HandConfig":
        """Load calibration from YAML over the code defaults.

        Runtime fields that may exist in older YAML files, such as gains,
        current limits, port, baudrate, and model constants, are ignored.
        """
        side = side.lower()
        default_path = default_config_path(side)
        path = pathlib.Path(path).expanduser() if path is not None else default_path
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        _check_side(data, side)
        motor_ids = tuple(
            int(motor_id) for motor_id in data.get("motor_ids", DEFAULT_MOTOR_IDS)
        )
        config = cls(motor_ids=motor_ids, side=side, calibration_path=path)
        updates = {}
        for key in _MOTOR_VALUE_FIELDS:
            if key in data:
                val = data[key]
                if isinstance(val, dict):
                    updates[key] = tuple(
                        _lookup_motor_value(val, int(mid), key) for mid in motor_ids
                    )
                elif isinstance(val, list):
                    updates[key] = tuple(float(value) for value in val)
        if updates:
            config = replace(config, **updates)
        if require_calibrated:
            config.validate()
            if config.motor_ids != DEFAULT_MOTOR_IDS or not np.any(config.home_offsets_array):
                raise ValueError(f"Home all 13 {side} motors in ID order before teleoperation")
        return config
