"""Synchronized quintic setpoints for the taught camera poses."""
import math


STEP_SECONDS = 0.12
TARGET_TOLERANCE = 10
STILL_TOLERANCE = 3
SETTLE_SECONDS = 0.12
SETTLE_TIMEOUT = 1.5

# Tick/s, tick/s², tick/s³. Conservative until no-load commissioning.
AXIS_LIMITS = {
    1: (260.0, 480.0, 2600.0),
    2: (90.0, 180.0, 1000.0),
    3: (90.0, 180.0, 1000.0),
    4: (90.0, 180.0, 1000.0),
    5: (90.0, 180.0, 1000.0),
}


def trajectory(start, targets, minimum_seconds):
    """Yield segment duration and synchronized targets on a rest-to-rest curve."""
    required = max(minimum_seconds, STEP_SECONDS)
    for sid, target in targets.items():
        distance = abs(target - start[sid])
        speed, acceleration, jerk = AXIS_LIMITS[sid]
        required = max(required, 1.875 * distance / speed,
                       math.sqrt(10 / math.sqrt(3) * distance / acceleration),
                       (60 * distance / jerk) ** (1 / 3))
    count = math.ceil(required / STEP_SECONDS)
    for index in range(1, count + 1):
        u = index / count
        progress = u**3 * (10 + u * (-15 + 6 * u))
        yield {
            sid: round(start[sid] + (target - start[sid]) * progress)
            for sid, target in targets.items()
        }


def photo_targets(start, target, taught):
    """Return the movable axes, or None when outside the taught camera region."""
    base = [pose[0] for pose in taught]
    wrist = {pose[3] for pose in taught}
    if not min(base) - TARGET_TOLERANCE <= start[1] <= max(base) + TARGET_TOLERANCE:
        return None
    if min(abs(start[4] - tick) for tick in wrist) > TARGET_TOLERANCE:
        return None
    if any(abs(start[sid] - target[sid]) > TARGET_TOLERANCE for sid in (2, 3, 5)):
        return None
    return {sid: target[sid] for sid in (1, 4)
            if abs(start[sid] - target[sid]) > TARGET_TOLERANCE}


def reentry_targets(start, target, center, measured_starts):
    """Reuse a measured joint-space path to the normal center pose."""
    if list(target.values()) != center or not any(
            len(pose) == len(target) and all(
                abs(start[sid] - tick) <= 6 for sid, tick in zip(target, pose))
            for pose in measured_starts):
        return None
    return {sid: tick for sid, tick in target.items()
            if abs(start[sid] - tick) > TARGET_TOLERANCE}
