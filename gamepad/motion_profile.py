"""Portable policy action semantics for the local FAIRINO workcell project."""

COMPATIBLE = {
    "target": ("servoj", "movej"),
    "velocity": ("servoj", "servojv"),
    "impedance": ("servomit",),
}


def validate_profile(profile):
    if (type(profile) is not dict or set(profile) != {"version", "action", "method"}
            or type(profile["version"]) is not int or profile["version"] != 1):
        raise ValueError("Expected a version 1 FR3 policy motion profile")
    action, method = profile["action"], profile["method"]
    if (type(action) is not str or action not in COMPATIBLE or type(method) is not str
            or (method != "auto" and method not in COMPATIBLE[action])):
        raise ValueError("Select a motion interface compatible with this policy action")
    return dict(profile)


def policy_method(profile):
    profile = validate_profile(profile)
    if profile["method"] == "auto":
        return COMPATIBLE[profile["action"]][0]
    return profile["method"]


def default_method(mode, servo_ready):
    """Pick a native reviewed target executor for the current control-box mode."""
    if mode == "manual":
        return "manual"
    if mode == "automatic":
        return "servoj" if servo_ready is True else "wave"
    raise ValueError("Read the controller operating mode before reviewing a target")
