from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from seeed_moveit import launch_description


def generate_launch_description():
    return launch_description("move_group")
