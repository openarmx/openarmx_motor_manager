"""Read configuration and show SDK origins without opening a CAN bus."""
from pathlib import Path
import sys
_REPO_ROOT = str(Path(__file__).resolve().parents[1])
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

import json

from openarmx_arm_driver import MotorConfigLoader
from openarmx_arm_driver.diagnostics import runtime_information


def main():
    configuration = MotorConfigLoader()
    print(json.dumps({
        "runtime": runtime_information(),
        "joint_one_limits": configuration.get_all_limits(1),
    }, indent=2))


if __name__ == "__main__":
    main()
