"""Illustrative speed-loop and mechanical response; not a firmware simulation."""

import math

from vfd_sim.models.motor_models import (IM_PARAMETERS, PMSM_PARAMETERS, Parameter,
                          induction_point, pmsm_point, validate)


SIM_PARAMETERS = (
    Parameter("target", "Target speed", "rpm", 1200, 0, 10000, "Final forward speed command."),
    Parameter("initial", "Initial spinning speed", "rpm", 900, 0, 10000, "Starting speed in Flying Start; Loaded Start always starts at zero."),
    Parameter("delay", "Flying-start delay", "s", 0.5, 0, 5, "Coast before ideal speed capture. No speed search or DC braking is modeled."),
    Parameter("threshold", "Zero-speed threshold", "rpm", 30, 0, 500, "Captured speed below this threshold is treated as zero."),
    Parameter("ramp", "Acceleration / deceleration time", "s", 3, 0.2, 20, "Time to change speed by the larger of target and captured speed."),
    Parameter("inertia", "Total inertia J", "kg.m2", 0.5, 0.02, 10, "Motor plus load inertia. Higher inertia slows acceleration."),
    Parameter("load_before", "Initial load torque", "N.m", 5, 0, 200, "Constant opposing load torque before the load step."),
    Parameter("load_after", "Load torque after step", "N.m", 15, 0, 200, "Constant opposing load torque after the load step."),
    Parameter("step_time", "Load step time", "s", 3, 0, 20, "Time from the start of the simulation when load torque changes."),
    Parameter("friction", "Viscous friction", "N.m/(rad/s)", 0.01, 0, 1, "Adds opposing torque proportional to mechanical speed."),
    Parameter("torque_limit", "Drive torque limit", "N.m", 100, 1, 500, "Symmetric torque limit; the motor's modeled capability may be lower."),
    Parameter("kp", "Speed proportional gain", "N.m/(rad/s)", 2, 0, 20, "Proportional speed-loop gain. High gain may produce oscillations."),
    Parameter("ki", "Speed integral gain", "N.m/rad", 4, 0, 50, "Integral speed-loop gain with conditional anti-windup."),
    Parameter("duration", "Simulation duration", "s", 8, 1, 20, "The complete time history is recomputed whenever inputs change."),
)


def _validate_sim(values):
    for spec in SIM_PARAMETERS:
        value = values[spec.key]
        if not math.isfinite(value) or not spec.minimum <= value <= spec.maximum:
            raise ValueError(f"{spec.label} must be between {spec.minimum:g} and {spec.maximum:g}.")


def _torque_envelope(mode, motor, max_speed, count=161):
    speeds = [max_speed * i / (count - 1) for i in range(count)]
    envelope = []
    for speed in speeds:
        if mode == "IM":
            f = max(1.0, speed * motor["poles"] / 120)
            if f > 400:
                envelope.append(0.0)
                continue
            params = dict(motor, command=f)
            synchronous = 120 * f / motor["poles"]
            # Approximate the motoring peak of the steady-state V/f curve.
            maximum = max(induction_point(synchronous * i / 40, params)[0]
                          for i in range(41))
            envelope.append(maximum)
        else:
            point = pmsm_point(speed, motor, steps=100)
            envelope.append(point[0] if point is not None else 0.0)
    return speeds, envelope


def simulate(mode, motor, settings, flying=False, dt=0.005):
    """Return sampled time histories from an idealized forward-only speed loop.

    Flying start coasts for the delay and captures the actual speed perfectly;
    no measurement dynamics, search, phase synchronization, or DC braking.
    """
    if mode not in ("IM", "PMSM"):
        raise ValueError("Unknown motor type.")
    validate(motor, IM_PARAMETERS if mode == "IM" else PMSM_PARAMETERS)
    _validate_sim(settings)
    if not math.isfinite(dt) or not 0 < dt <= 0.01:
        raise ValueError("Simulation time step must be positive and at most 0.01 s.")
    max_speed = max(100.0, settings["target"], settings["initial"] if flying else 0.0) * 1.5
    _, envelope = _torque_envelope(mode, motor, max_speed)

    def available(speed):
        index = min(abs(speed) / max_speed * (len(envelope) - 1), len(envelope) - 1)
        lower = int(index)
        upper = min(lower + 1, len(envelope) - 1)
        return envelope[lower] + (envelope[upper] - envelope[lower]) * (index - lower)

    duration = settings["duration"]
    intervals = math.ceil(duration / dt)
    dt = duration / intervals
    omega = (settings["initial"] if flying else 0.0) * 2 * math.pi / 60
    reference = 0.0
    integral = 0.0
    torque = 0.0
    captured = not flying
    ramp_rate = max(settings["target"], 1.0) / settings["ramp"]
    # A fixed actuator lag is an educational approximation, not a current-loop model.
    response = 1 - math.exp(-dt / 0.03)
    history = {key: [] for key in ("time", "speed", "reference", "torque", "load", "power", "limit")}
    for i in range(intervals + 1):
        t = i * dt
        speed = omega * 60 / (2 * math.pi)
        load = settings["load_before"] if t < settings["step_time"] else settings["load_after"]
        load += settings["friction"] * omega
        limit = min(settings["torque_limit"], available(speed))
        if not captured and t >= settings["delay"]:
            captured = True
            reference = speed if speed >= settings["threshold"] else 0.0
            ramp_rate = max(settings["target"], reference, 1.0) / settings["ramp"]
        if captured:
            torque = max(-limit, min(limit, torque))
        history["time"].append(t)
        history["speed"].append(speed)
        history["reference"].append(reference if captured else None)
        history["torque"].append(torque)
        history["load"].append(load)
        history["power"].append(torque * omega / 1000)
        history["limit"].append(limit if captured else 0.0)
        if i == intervals:
            break
        if captured:
            delta = max(-ramp_rate * dt, min(ramp_rate * dt, settings["target"] - reference))
            reference += delta
            error = reference * 2 * math.pi / 60 - omega
            raw = settings["kp"] * error + integral
            command = max(-limit, min(limit, raw))
            if -limit < raw < limit or (raw >= limit and error < 0) or (raw <= -limit and error > 0):
                integral += settings["ki"] * error * dt
            torque += (command - torque) * response
            torque = max(-limit, min(limit, torque))
        else:
            torque = 0.0
        omega = max(0.0, omega + (torque - load) / settings["inertia"] * dt)
    return history
