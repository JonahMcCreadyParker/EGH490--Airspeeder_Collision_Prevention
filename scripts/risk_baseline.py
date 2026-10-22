"""Telemetry-only prediction and deterministic pair-envelope baselines.

No route, controller, desired gap or flight-limit inputs are accepted.
Envelope radii are combined centre-to-centre pair clearances, not per-aircraft
radii. They are experimental thresholds, not collision probabilities.
"""
import math
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/airspeeder_core'))
from airspeeder_core.cpa import calculate_cpa

MODELS = ('CV', 'CA', 'CT')
# Experimental estimator guard, independent of race/controller settings.
CT_SPEED_FLOOR_MPS = 0.5


def coordinated_turn_rate(state):
    """Signed horizontal rate in rad/s (world XY counterclockwise positive).

    Below 0.5 m/s the turn estimate is ill-conditioned; use CV instead.
    Tangential acceleration is deliberately excluded from constant-speed CT.
    """
    _, v, a = state
    speed2 = float(v[0]**2 + v[1]**2)
    if speed2 < CT_SPEED_FLOOR_MPS**2:
        return 0.
    return float((v[0]*a[1] - v[1]*a[0])/speed2)


def state_from_history(times, positions, now, window=0.5, max_gap=0.15):
    """Fit a causal quadratic to recent positions for common CV/CA/CT inputs."""
    end = np.searchsorted(times, now, side='right')
    start = np.searchsorted(times, now-window)
    t, p = times[start:end], positions[start:end]
    if len(t) < 5 or t[-1]-t[0] < window*0.8:
        return None
    if now-t[-1] > max_gap or np.max(np.diff(t)) > max_gap:
        return None
    # The fit uses past data only; its derivatives are shared by all predictors.
    coefficients = np.polynomial.polynomial.polyfit(t-now, p, 2)
    return coefficients[0], coefficients[1], 2*coefficients[2]


def predict(state, offsets, model):
    if model not in MODELS:
        raise ValueError('Expected CV, CA or CT.')
    p, v, a = state
    t = np.asarray(offsets)[:, None]
    if model != 'CT':
        return p + t*v + (0.5*t*t*a if model == 'CA' else 0.)
    omega = coordinated_turn_rate(state)
    theta = omega*t[:, 0]
    # Sinc forms preserve the straight-line limit without cancellation.
    along = t[:, 0]*np.sinc(theta/np.pi)
    across = 0.5*omega*t[:, 0]**2*np.sinc(theta/(2*np.pi))**2
    result = p + t*v  # Independent vertical constant velocity.
    result[:, 0] = p[0] + along*v[0] - across*v[1]
    result[:, 1] = p[1] + across*v[0] + along*v[1]
    return result


def observed_at(times, positions, targets, max_gap=0.15):
    """Interpolate only short observed brackets, never extrapolate."""
    result = []
    for target in targets:
        right = np.searchsorted(times, target)
        if right < len(times) and abs(times[right]-target) < 1e-8:
            result.append(positions[right])
        elif right == 0 or right == len(times) or times[right]-times[right-1] > max_gap:
            return None
        else:
            alpha = (target-times[right-1])/(times[right]-times[right-1])
            result.append(positions[right-1]*(1-alpha)+positions[right]*alpha)
    return np.asarray(result)


def envelope_metrics(offsets, relative_positions, radii):
    """Continuous sphere entry on piecewise-linear paths and linear radii.

    CA paths are discretised by the caller. Segment intersection avoids
    skipping a fast crossing between prediction samples.
    """
    minimum_clearance = math.inf
    first_entry = None
    duration = 0.
    for t0, t1, r0, r1, radius0, radius1 in zip(
            offsets[:-1], offsets[1:], relative_positions[:-1],
            relative_positions[1:], radii[:-1], radii[1:]):
        dr, ds = r1-r0, radius1-radius0
        # Roots of |r0 + u*dr|^2 - (radius0 + u*ds)^2.
        coefficients = [float(dr@dr-ds*ds),
                        float(2*(r0@dr-radius0*ds)),
                        float(r0@r0-radius0**2)]
        roots = np.roots(np.trim_zeros(coefficients, 'f')) if any(coefficients) else []
        breaks = sorted([0.,1.] + [float(x.real) for x in roots
                         if abs(x.imag) < 1e-8 and 0 < x.real < 1])
        # Closest centre separation on this segment, with radius at that time.
        u = float(np.clip(-r0@dr/(dr@dr),0,1)) if dr@dr > 0 else 0.
        # Clearance minimum found by convex scalar minimisation (no SciPy).
        lo, hi = 0., 1.
        for _ in range(35 if ds != 0 else 0):
            left, right = lo+(hi-lo)/3, hi-(hi-lo)/3
            clearance = lambda x: np.linalg.norm(r0+x*dr)-(radius0+x*ds)
            if clearance(left) < clearance(right):
                hi = right
            else:
                lo = left
        candidates = [0.,1.,u] + ([(lo+hi)/2] if ds != 0 else [])
        minimum_clearance = min(minimum_clearance, *[
            float(np.linalg.norm(r0+x*dr)-(radius0+x*ds)) for x in candidates])
        for left, right in zip(breaks, breaks[1:]):
            mid = (left+right)/2
            if np.linalg.norm(r0+mid*dr) <= radius0+mid*ds+1e-9:
                entry = t0+left*(t1-t0)
                first_entry = entry if first_entry is None else min(first_entry,entry)
                duration += (right-left)*(t1-t0)
        for x in breaks:
            if abs(np.linalg.norm(r0+x*dr)-(radius0+x*ds)) < 1e-8:
                entry = t0+x*(t1-t0)
                first_entry = entry if first_entry is None else min(first_entry,entry)
    return dict(minimum_clearance_m=minimum_clearance,
                first_entry_s=first_entry, breach_duration_s=duration)


def pair_risk(states, offsets, model, pair_clearance, response_s,
              uncertainty_growth_mps=0.):
    """Compare fixed and closing-speed envelopes on the same forecast."""
    r, v = states[1][0]-states[0][0], states[1][1]-states[0][1]
    distance = np.linalg.norm(r)
    closing = max(0.,float(-r@v/distance)) if distance > 1e-9 else 0.
    relative = predict(states[1],offsets,model)-predict(states[0],offsets,model)
    fixed = np.full(len(offsets),pair_clearance)
    dynamic = fixed + closing*response_s + np.asarray(offsets)*uncertainty_growth_mps
    return dict(closing_speed_mps=closing,
                cv_cpa=calculate_cpa(states[0][0],states[0][1],
                                     states[1][0],states[1][1],horizon=float(offsets[-1])),
                fixed=envelope_metrics(offsets,relative,fixed),
                dynamic=envelope_metrics(offsets,relative,dynamic))


def validate_layers(fractions):
    """Three cumulative radial boundaries; outer envelope is always 100%."""
    values = tuple(fractions)
    if (len(values) != 3 or not all(math.isfinite(x) for x in values)
            or not 0 < values[0] < values[1] < values[2] or values[2] != 1.):
        raise ValueError('Layer boundaries must satisfy 0 < inner < middle < outer = 1.')
    return values


def heading_envelope(states, offsets, model, pair_axes, response_s,
                     uncertainty_growth_mps=0., heading_speed_floor=0.5,
                     layer_fractions=None):
    """Pair-displacement ellipsoids in each aircraft's horizontal motion frame.

    Axes are combined pair margins, not two physical aircraft ellipsoids.
    Heading means ground-track direction, not attitude yaw. Below the speed
    floor use an isotropic envelope: stationary heading is undefined.
    Geometry is frozen at forecast issue, then uncertainty expands all axes.
    Each directional radius grows by abs(relative velocity component)*response.
    This protects against lateral crossings as well as longitudinal closure.
    """
    base = np.asarray(pair_axes,dtype=float)
    fractions = validate_layers(layer_fractions) if layer_fractions is not None else None
    offsets = np.asarray(offsets,dtype=float)
    if base.shape != (3,) or not np.isfinite(base).all() or np.any(base <= 0):
        raise ValueError('Three finite positive combined pair axes are required.')
    if not all(math.isfinite(x) and x >= 0 for x in
               (response_s,uncertainty_growth_mps)) or not math.isfinite(heading_speed_floor) or heading_speed_floor <= 0:
        raise ValueError('Response/growth must be nonnegative; heading floor positive.')
    if len(offsets) < 2 or offsets[0] != 0 or not np.isfinite(offsets).all() or np.any(np.diff(offsets) <= 0):
        raise ValueError('Offsets must increase strictly from zero.')
    paths = [predict(state,offsets,model) for state in states]
    results = []
    for ownship in (0,1):
        intruder = 1-ownship
        velocity = states[ownship][1]
        relative_velocity = states[intruder][1]-velocity
        fallback = np.linalg.norm(velocity[:2]) < heading_speed_floor
        heading = 0. if fallback else math.atan2(velocity[1],velocity[0])
        c,s = math.cos(heading),math.sin(heading)
        rotation = np.array([[c,s,0],[-s,c,0],[0,0,1.]])
        relative = (paths[intruder]-paths[ownship])@rotation.T
        if fallback:
            axes = np.full(3,max(base)+np.linalg.norm(relative_velocity)*response_s)
        else:
            axes = base + np.abs(rotation@relative_velocity)*response_s
        forecast_axes = axes + offsets[:,None]*uncertainty_growth_mps
        # A unit sphere in scaled coordinates represents the ellipsoid.
        # Changing axes and CA paths give a piecewise-linear approximation.
        metric = envelope_metrics(offsets,relative/forecast_axes,np.ones(len(offsets)))
        normalized = metric.pop('minimum_clearance_m')
        result = dict(ownship=ownship+1,heading_rad=heading,
                            isotropic_fallback=bool(fallback),
                            issue_semi_axes_m=axes.tolist(),
                            minimum_normalized_clearance=normalized,**metric)
        if fractions is not None:
            layers = []
            previous_fraction, previous_duration = 0.,0.
            for index,fraction in enumerate(fractions,1):
                boundary = (dict(metric,minimum_normalized_clearance=normalized)
                            if fraction == 1. else
                            envelope_metrics(offsets,relative/forecast_axes/fraction,np.ones(len(offsets))))
                if 'minimum_clearance_m' in boundary:
                    boundary['minimum_normalized_clearance'] = boundary.pop('minimum_clearance_m')
                layers.append(dict(layer=index,inner_fraction=previous_fraction,
                                   outer_fraction=fraction,
                                   issue_semi_axes_m=(axes*fraction).tolist(),
                                   region_duration_s=max(0.,boundary['breach_duration_s']-previous_duration),
                                   **boundary))
                previous_fraction,previous_duration = fraction,boundary['breach_duration_s']
            result['layers'] = layers
            radius_now = float(np.linalg.norm(relative[0]/forecast_axes[0]))
            result['current_layer'] = next(
                (i for i,f in enumerate(fractions,1) if radius_now <= f),None)
        results.append(result)
    entries = [r['first_entry_s'] for r in results if r['first_entry_s'] is not None]
    return dict(per_vehicle=results,
                first_entry_s=min(entries) if entries else None,
                minimum_normalized_clearance=min(r['minimum_normalized_clearance'] for r in results),
                combination='breach if either ownship pair-displacement envelope is entered')
