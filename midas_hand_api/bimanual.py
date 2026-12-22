"""Manage independent buses, even when both hands use motor IDs 0 through 12."""

from contextlib import ExitStack, contextmanager
from pathlib import Path
from typing import Optional

from .config import HandConfig
from .hand import MidasHand
from .tactile import PaxiniHandSensor


def validate_ports(**ports: str) -> None:
    """Reject missing ports and aliases of the same serial device."""
    devices = {}
    for role, port in ports.items():
        if not port or not str(port).strip():
            raise ValueError(f"An explicit port is required for {role}")
        device = Path(port).expanduser().resolve()
        if device in devices:
            raise ValueError(f"{role} and {devices[device]} share the same port: {device}")
        devices[device] = role


@contextmanager
def open_hands(
    *,
    left: HandConfig,
    right: HandConfig,
    left_tactile: Optional[PaxiniHandSensor] = None,
    right_tactile: Optional[PaxiniHandSensor] = None,
):
    """Open both hands without enabling torque. Close both on any exit."""
    configs = {"left": left, "right": right}
    sensors = {"left": left_tactile, "right": right_tactile}
    ports = {}
    for side, config in configs.items():
        if config.side != side:
            raise ValueError(f"Expected {side} configuration")
        config.validate()
        ports[side] = config.port
        if sensors[side] is not None:
            ports[side + "_tactile"] = sensors[side].config.port
    validate_ports(**ports)
    if left.config_path.resolve() == right.config_path.resolve():
        raise ValueError("Each hand needs a separate calibration file")

    with ExitStack() as stack:
        hands = {}
        for side, config in configs.items():
            hand = MidasHand(config, autoconnect=False, tactile_sensor=sensors[side])
            stack.callback(hand.close)
            hand.connect()
            hands[side] = hand
        yield hands
