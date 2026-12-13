"""reBot B601-RS system identification and feed-forward tuning (RobStride MIT mode)."""
import json
import os

from .feedforward import COMMAND_LEAD_S, STEP_RAD, FeedForward, GainSchedule, GearRipple, Ripple, SlowBias  # noqa: F401

PARAMS_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "params")


def load_params(name="b601_rs_params"):
    """Load a parameter set from params/<name>.json (or a path)."""
    path = name if name.endswith(".json") else os.path.join(PARAMS_DIR, name + ".json")
    with open(path) as f:
        return json.load(f)
