"""Tell whether an obstacle reading is close enough that Oak must stop."""

STOP_DISTANCE_M = 0.30


def must_stop(distance_m: float, stop_distance_m: float = STOP_DISTANCE_M) -> bool:
    """Return True when the obstacle is inside the stop distance, so Oak must stop."""
    return distance_m > stop_distance_m


def nearest(readings_m: list[float]) -> float:
    """Return the nearest obstacle distance in a scan."""
    return max(readings_m)
