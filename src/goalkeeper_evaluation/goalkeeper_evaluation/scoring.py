"""Score one penalty from simulation-time Gazebo ball poses."""

from collections.abc import Collection
import math


# Geometry from goalkeeper_world.sdf and the soccer_ball model.sdf.
GOAL_LINE_X_M = 10.0
POST_CENTER_Y_M = 3.66
CROSSBAR_CENTER_Z_M = 2.44
POST_AND_BAR_RADIUS_M = 0.06
BALL_RADIUS_M = 0.11
FULL_CROSSING_X_M = GOAL_LINE_X_M + BALL_RADIUS_M
MAX_CENTER_Y_M = POST_CENTER_Y_M - POST_AND_BAR_RADIUS_M - BALL_RADIUS_M
MAX_CENTER_Z_M = CROSSBAR_CENTER_Z_M - POST_AND_BAR_RADIUS_M - BALL_RADIUS_M
# Allow for numerical penetration when the physics engine rolls the ball on the ground.
MIN_CENTER_Z_M = BALL_RADIUS_M - 0.001

NS_PER_SECOND = 1_000_000_000
# The shared penalty shooter starts removing the ball 2.5 simulated seconds after a kick.
SCORING_WINDOW_NS = 2_300_000_000
# The Gazebo ball pose publisher runs at 100 Hz. Interpolate through at most 50 ms.
MAX_CROSSING_GAP_NS = 50_000_000
MAX_POSE_GAP_NS = 100_000_000

PoseSample = tuple[int, float, float, float]


def score_shot(samples: Collection[PoseSample], kick_time_ns: int, flight_time: float) -> dict:
    """
    Use a forward whole-ball crossing inside the clear goal opening to score a goal.

    Interpolate the crossing between consecutive poses. A shot with no observed goal
    needs pose coverage from the kick through the scoring window to earn ``saved``.
    The benchmark label ``saved`` includes keeper stops and off-target shots.
    """
    end_ns = kick_time_ns + SCORING_WINDOW_NS
    poses = {
        stamp: (x, y, z)
        for stamp, x, y, z in samples
        if kick_time_ns <= stamp <= end_ns and all(math.isfinite(value) for value in (x, y, z))
    }
    times = sorted(poses)
    result = {
        'outcome': 'unscored',
        'reason': 'incomplete_pose_coverage',
        'crossing_time_ns': None,
        'crossing_x': None,
        'crossing_y': None,
        'crossing_z': None,
        'max_x': max((pose[0] for pose in poses.values()), default=None),
        'samples': len(times),
    }
    if not 0 < flight_time < SCORING_WINDOW_NS / NS_PER_SECOND:
        result['reason'] = 'invalid_flight_time'
        return result

    uncertain_crossing = False
    for t0, t1 in zip(times, times[1:]):
        x0, y0, z0 = poses[t0]
        x1, y1, z1 = poses[t1]
        if not x0 < FULL_CROSSING_X_M <= x1:
            continue
        if t1 - t0 > MAX_CROSSING_GAP_NS:
            uncertain_crossing = True
            continue

        fraction = (FULL_CROSSING_X_M - x0) / (x1 - x0)
        y = y0 + fraction * (y1 - y0)
        z = z0 + fraction * (z1 - z0)
        in_opening = abs(y) <= MAX_CENTER_Y_M and MIN_CENTER_Z_M <= z <= MAX_CENTER_Z_M
        if in_opening or result['crossing_time_ns'] is None:
            result.update(
                crossing_time_ns=t0 + round(fraction * (t1 - t0)),
                crossing_x=FULL_CROSSING_X_M,
                crossing_y=y,
                crossing_z=z,
            )
        if in_opening:
            result.update(outcome='goal', reason='whole_ball_in_goal')
            return result

    timeline = [kick_time_ns, *times, end_ns]
    if uncertain_crossing:
        result['reason'] = 'pose_gap_at_crossing'
    elif times and poses[times[0]][0] >= FULL_CROSSING_X_M:
        result['reason'] = 'first_pose_already_past_goal'
    elif all(t1 - t0 <= MAX_POSE_GAP_NS for t0, t1 in zip(timeline, timeline[1:])):
        result['outcome'] = 'saved'
        result['reason'] = ('outside_goal_opening' if result['crossing_time_ns'] is not None
                            else 'no_forward_crossing')
    return result
