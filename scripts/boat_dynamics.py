"""Shared nominal speed-dependent Nomoto model (real-time SI units).

Physics uses the original explicit Euler update. The collision predictor uses
the same coefficients with its existing exponential, coarser-step response.
Gaussian disturbances are applied only by physics, never by the predictor.
"""
import math

DEFAULT_K = 0.36
DEFAULT_T = 1.35
DEFAULT_LENGTH_M = 18.0
DEFAULT_MIN_STEERING_MPS = 3.0
DEFAULT_SURGE_TAU = 1.5
DEFAULT_MIN_FORWARD_MPS = 2.0


def nomoto_coefficients(speed, k=DEFAULT_K, t=DEFAULT_T,
                        length=DEFAULT_LENGTH_M, min_speed=DEFAULT_MIN_STEERING_MPS):
    steering_speed = max(abs(speed), min_speed)
    speed_sign = -1.0 if speed < -0.05 else 1.0
    return k * speed_sign * steering_speed / length, t * length / steering_speed


def forward_speed_command(throttle, yaw_error, min_forward, allow_minimum):
    forward_speed = throttle * max(0.0, math.cos(yaw_error))
    if allow_minimum and throttle > 0.0:
        return min(throttle, max(min_forward, forward_speed))
    return forward_speed


def velocity_step(u, r, u_cmd, delta, dt, *,
                  k=DEFAULT_K, t=DEFAULT_T, length=DEFAULT_LENGTH_M,
                  min_speed=DEFAULT_MIN_STEERING_MPS, tau=DEFAULT_SURGE_TAU,
                  rng=None, surge_sigma=0.05, yaw_sigma=math.radians(0.15)):
    """Friend's surge/Nomoto Euler integration and optional white-noise increments.

    Caller must skip this function entirely for a station-locked boat.
    """
    u += (u_cmd - u) / tau * dt
    current_k, current_t = nomoto_coefficients(u, k, t, length, min_speed)
    r += (current_k * delta - r) / current_t * dt
    if rng is not None:
        noise_speed_factor = min(abs(u), 1.0)
        r += math.sqrt(dt) * rng.gauss(0.0, yaw_sigma * noise_speed_factor)
        u += math.sqrt(dt) * rng.gauss(0.0, surge_sigma)
    return u, r
