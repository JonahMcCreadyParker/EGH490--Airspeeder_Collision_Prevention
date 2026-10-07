"""Constant-velocity closest approach between two vehicle centres."""

import math


def calculate_cpa(position_1, velocity_1, position_2, velocity_2,
                  horizon=3.0, speed_epsilon=1e-6):
    """Return future CPA/TCPA and CPA/TCPA within a finite horizon.

    Positions are metres, velocities are metres per second, and times are
    seconds. Both states must describe the same instant, frame and clock.
    """
    vectors = (position_1, velocity_1, position_2, velocity_2)
    if any(len(vector) != 3 for vector in vectors):
        raise ValueError('Each position and velocity must have 3 components.')
    if not all(math.isfinite(value) for vector in vectors for value in vector):
        raise ValueError('Positions and velocities must be finite.')
    if not math.isfinite(horizon) or horizon < 0.0:
        raise ValueError('horizon must be finite and non-negative.')
    if not math.isfinite(speed_epsilon) or speed_epsilon <= 0.0:
        raise ValueError('speed_epsilon must be finite and positive.')

    relative_position = tuple(position_2[i] - position_1[i] for i in range(3))
    relative_velocity = tuple(velocity_2[i] - velocity_1[i] for i in range(3))
    distance = math.hypot(*relative_position)
    relative_speed = math.hypot(*relative_velocity)

    if relative_speed <= speed_epsilon:
        # Separation is approximately constant. There is no unique raw TCPA;
        # choose now as the earliest closest approach in the future window.
        raw_tcpa = None
        tcpa = 0.0
        motion = 'negligible relative motion'
    else:
        dot_product = sum(relative_position[i] * relative_velocity[i]
                          for i in range(3))
        raw_tcpa = -dot_product / relative_speed**2
        tcpa = max(0.0, raw_tcpa)
        if raw_tcpa > 0.0:
            motion = 'approaching'
        elif raw_tcpa < 0.0:
            motion = 'separating'
        else:
            motion = 'at closest approach'

    window_tcpa = min(tcpa, horizon)

    def separation_at(time_offset):
        return math.hypot(*(relative_position[i]
                            + relative_velocity[i] * time_offset
                            for i in range(3)))

    return {
        'distance': distance,
        'relative_speed': relative_speed,
        'raw_tcpa': raw_tcpa,
        'tcpa': tcpa,
        'dcpa': separation_at(tcpa),
        'window_tcpa': window_tcpa,
        'window_dcpa': separation_at(window_tcpa),
        'motion': motion,
    }