"""Deterministic route-normal variation and bounded follower pacing (no ROS)."""
import bisect
import math


def offset_route(points, amplitude_m=1.0, wavelength_m=900.0, taper_m=80.0):
    if not all(math.isfinite(v) for v in (amplitude_m, wavelength_m, taper_m)) or not 0 <= amplitude_m <= 1 or wavelength_m < 100 or taper_m < 20:
        raise ValueError("Unsupported race offset settings")
    distance = [0.0]
    for a, b in zip(points, points[1:]):
        distance.append(distance[-1]+math.dist(a, b))
    result = []
    for i, p in enumerate(points):
        lo = max(0, bisect.bisect_left(distance, distance[i]-5))
        hi = min(len(points)-1, bisect.bisect_left(distance, distance[i]+5))
        dx, dy = points[hi][0]-points[lo][0], points[hi][1]-points[lo][1]
        length = math.hypot(dx, dy)
        edge = min(1.0, distance[i]/taper_m, (distance[-1]-distance[i])/taper_m)
        envelope = edge**3*(10-15*edge+6*edge**2)
        offset = amplitude_m*envelope*math.sin(2*math.pi*distance[i]/wavelength_m)
        result.append((p[0]-offset*dy/length, p[1]+offset*dx/length, p[2]))
    return result


def desired_gap(elapsed, base_m=14.0, amplitude_m=8.0, period_s=60.0):
    if not all(math.isfinite(v) for v in (elapsed, base_m, amplitude_m, period_s)) or base_m-amplitude_m < 6 or amplitude_m < 0 or period_s < 30:
        raise ValueError("Gap must stay at least 6 m with a period of at least 30 s")
    omega = 2*math.pi/period_s
    return base_m+amplitude_m*math.sin(omega*elapsed), amplitude_m*omega*math.cos(omega*elapsed)


def follower_rate(previous, dt, nominal_speed, leader_speed, gap_error, gap_rate, separation_m=math.inf, closing_speed=0.0):
    """Only slow the already acceleration-limited follower plan; never overspeed it."""
    desired_speed = max(0.0, leader_speed-gap_rate+0.25*gap_error)
    # A measured-distance cap reduces closing speed near the 6 m objective.
    # It supplements route progress; this is not an avoidance guarantee.
    distance_cap = leader_speed+0.7*(separation_m-6.0)-0.3*max(0.0, closing_speed)
    desired_speed = min(desired_speed, max(0.0, distance_cap))
    target = min(1.0, max(0.0, desired_speed/max(0.5, nominal_speed)))
    # Smooth the pacing rate; do not differentiate telemetry into acceleration FF.
    step = max(0.0, dt)*0.15
    return max(0.0, min(1.0, previous+max(-step, min(step, target-previous))))
