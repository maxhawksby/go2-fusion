"""
Turn a scan in steps, so one refused turn does not end the whole look around.

Nav2's Spin refuses a turn when Oak's rotating footprint would touch something
on the costmap within its look-ahead; next to a wall a full 360 degree turn is
often refused within about 1.5 s. A stepped scan asks for the turn in smaller
pieces. When a piece is refused, the next pieces go the other way round, toward
the headings not yet covered. Once both ways have been refused, the scan ends
with what it covered.

Headings are tracked from the commanded turns, relative to where the scan
started: a refused piece counts as no turn. Nothing here needs ROS.
"""

import math

# A scan that covered less than this share of a full turn counts as aborted.
FINISHED_ENOUGH_SHARE = 0.5
# A scan counts as a full look around from this share of a full turn.
FULL_TURN_SHARE = 0.95


class ScanPlan:
    """The pieces of one stepped scan, and what they have covered so far."""

    def __init__(self, total, steps):
        self.total = abs(total)
        self.steps = max(1, int(steps))
        self.step = self.total / self.steps
        self.max_steps = 1 if self.steps == 1 else 2 * self.steps
        self.direction = 1.0
        self.heading = 0.0
        self.low = 0.0
        self.high = 0.0
        self.refused = set()
        self.refusals = 0
        self.asked = 0
        self.pending = None

    def coverage(self):
        """Return how much of a turn (radians) the scan has looked across."""
        return self.high - self.low

    def done(self):
        """Return True once the scan is complete, refused both ways, or out of steps."""
        if self.coverage() >= self.total - 1e-9:
            return True
        if len(self.refused) == 2 or self.asked >= self.max_steps:
            return True
        return False

    def next_turn(self):
        """Return the signed turn (radians) to ask Nav2 for next."""
        self.pending = self.direction * self.step
        self.asked += 1
        return self.pending

    def record(self, finished):
        """Note whether Nav2 finished the last turn; switch direction if not."""
        if finished:
            self.heading += self.pending
            self.low = min(self.low, self.heading)
            self.high = max(self.high, self.heading)
        else:
            self.refusals += 1
            self.refused.add(self.direction)
            self.direction = -self.direction
        self.pending = None

    def finished_enough(self):
        """Return True if the scan saw enough to count as a scan, gaps and all."""
        return self.coverage() >= FINISHED_ENOUGH_SHARE * self.total - 1e-9

    def full_turn(self):
        """Return True if the scan looked all the way around."""
        return self.coverage() >= FULL_TURN_SHARE * 2.0 * math.pi
