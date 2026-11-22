"""Conservative readiness checks for VORA Pico Motion 4.6.

Software references are not physical position verification.
"""

JOINTS = ("base", "shoulder", "elbow", "wrist")


def check_readiness(response):
    """Return (ready, reasons) from a Pico STATUS response."""
    reasons = []

    if not isinstance(response, dict) or response.get("ok") is not True:
        return False, ["Missing or rejected Pico STATUS response"]

    data = response.get("data")
    if not isinstance(data, dict):
        return False, ["Missing controller status data"]

    if data.get("hardware_motion_enabled") is not True:
        reasons.append("Hardware movement is disabled")

    motion = data.get("motion")
    if not isinstance(motion, dict):
        reasons.append("Missing motion status")
    else:
        if motion.get("active") is not False:
            reasons.append("Motion routine is active or unknown")
        if motion.get("fault"):
            reasons.append("Controller fault: " + str(motion["fault"]))

    joints = data.get("joints")
    if not isinstance(joints, dict):
        reasons.append("Missing joint status")
    else:
        for name in JOINTS:
            joint = joints.get(name)
            if not isinstance(joint, dict):
                reasons.append(name + ": missing status")
                continue

            if joint.get("homed") is not True:
                reasons.append(name + ": not homed")

            if joint.get("enabled") is not True:
                reasons.append(name + ": not enabled")

            if joint.get("stopped") is not False:
                reasons.append(name + ": STOP active or unknown")

            if joint.get("moving") is not False:
                reasons.append(name + ": moving or unknown")

            limits = joint.get("limits")
            if not (
                isinstance(limits, (list, tuple))
                and len(limits) == 2
                and all(isinstance(x, (int, float)) for x in limits)
                and limits[0] < limits[1]
            ):
                reasons.append(name + ": limits not configured")

            if joint.get("outside_limits") is not False:
                reasons.append(name + ": outside limits or unknown")

    return not reasons, reasons


def check_motion_complete(response):
    """Return (complete, reasons) using full Pico STATUS data."""
    if not isinstance(response, dict) or response.get("ok") is not True:
        return False, ["Missing or rejected status response"]

    data = response.get("data")
    if not isinstance(data, dict):
        return False, ["Missing status data"]

    reasons = []
    motion = data.get("motion")

    if not isinstance(motion, dict):
        reasons.append("Missing motion status")
    else:
        if motion.get("active") is not False:
            reasons.append("Motion routine still active")
        if motion.get("fault"):
            reasons.append("Controller fault: " + str(motion["fault"]))

    joints = data.get("joints")
    if not isinstance(joints, dict):
        reasons.append("Missing joint status")
    else:
        for name in JOINTS:
            joint = joints.get(name)
            if not isinstance(joint, dict):
                reasons.append(name + ": missing status")
            elif joint.get("moving") is not False:
                reasons.append(name + ": still moving")

    return not reasons, reasons
