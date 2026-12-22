"""Demo: finger-touch sequence followed by Kapandji sweep, repeated in a loop.

Usage::

    python examples/demo.py
    python examples/demo.py --hand-port /dev/ttyUSB0

For live tactile visualization, run
``python -m midas_hand_api.tactile.paxini_tactile_qt`` in a separate terminal.
"""

import argparse
import time

import numpy as np

import finger_touch
import kapandji_test as kapandji
from midas_hand_api import HandConfig, MidasHand


def run_kapandji(hand: MidasHand) -> None:
    print("\n=== Kapandji sequence ===")
    target = np.zeros(len(hand.motor_ids))
    previous_finger_name = None

    for finger_name in ("index", "middle", "ring"):
        kapandji.run_finger_sequence(
            hand,
            finger_name,
            target,
            previous_finger_name,
        )
        previous_finger_name = finger_name

    print("Returning to zero.")
    kapandji.command_and_wait(hand, np.zeros(len(hand.motor_ids)))


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--hand-port", default=None, help="Dynamixel hand port (auto-detected if omitted)")
    parser.add_argument("--side", choices=("right", "left"), default="right")
    args = parser.parse_args()

    hand: MidasHand | None = None
    try:
        hand = MidasHand(HandConfig.for_motion(side=args.side, port=args.hand_port))
        print(f"Hand connected on {hand.port}")

        hand.configure(enable_torque=False)
        hand.enable_torque()

        time.sleep(1.0)

        while True:
            hand.set_motion_profile(
                profile_velocity_rad_s=3.5,
                profile_acceleration_rad_s2=30.0,
                motor_ids=hand.motor_ids,
            )

            print("\n=== Finger-touch sequence ===")
            finger_touch.run_sequence(hand)

            hand.set_motion_profile(
                profile_velocity_rad_s=3.5,
                profile_acceleration_rad_s2=30.0,
                motor_ids=hand.motor_ids,
            )

            run_kapandji(hand)

            print("\nRestarting in 7 s...")
            time.sleep(7.0)

    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        print("Disabling torque. Please wait...")
        if hand is not None:
            hand.shutdown()


if __name__ == "__main__":
    main()
