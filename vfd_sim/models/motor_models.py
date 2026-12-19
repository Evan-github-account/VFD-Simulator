"""Simplified, steady-state motor models for education, not drive commissioning."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Parameter:
    key: str
    label: str
    unit: str
    default: float
    minimum: float
    maximum: float
    explanation: str


IM_PARAMETERS = (
    Parameter("voltage", "Rated line voltage", "V RMS", 400, 1, 2000, "Voltage is limited above base frequency. Higher voltage generally increases flux and available torque."),
    Parameter("frequency", "Base frequency", "Hz", 50, 1, 400, "Sets rated V/f and synchronous speed. Use the motor nameplate value."),
    Parameter("poles", "Number of poles", "poles", 4, 2, 40, "More poles reduce synchronous speed at a given frequency. Must be even."),
    Parameter("rs", "Stator resistance Rs", "ohm", 0.6, 0.001, 100, "Affects low-speed voltage drop, copper loss and torque; low-speed voltage boost may be needed."),
    Parameter("rr", "Rotor resistance Rr'", "ohm", 0.4, 0.001, 100, "Higher rotor resistance moves peak torque to a higher slip."),
    Parameter("lls", "Stator leakage Lls", "mH", 3, 0.01, 1000, "Leakage inductance increases leakage reactance and affects current and peak torque."),
    Parameter("llr", "Rotor leakage Llr'", "mH", 3, 0.01, 1000, "Rotor leakage affects reactance, starting torque and peak torque."),
    Parameter("lm", "Magnetizing inductance Lm", "mH", 100, 0.1, 5000, "Determines magnetizing current and air-gap flux. Magnetic saturation is neglected."),
    Parameter("command", "Output frequency", "Hz", 50, 0.5, 400, "Drive output frequency used for the torque and current curves."),
    Parameter("boost", "Low-frequency voltage boost", "V RMS", 10, 0, 1000, "Compensates for low-speed stator voltage drop. Excessive boost can cause overcurrent."),
)

PMSM_PARAMETERS = (
    Parameter("voltage", "Available line voltage", "V RMS", 400, 1, 2000, "Fundamental steady-state line voltage limit, affected by the DC bus and modulation."),
    Parameter("current", "Phase current limit", "A RMS", 20, 0.01, 1000, "Current limit determines low-speed torque capability; continuous steady state is assumed."),
    Parameter("poles", "Number of poles", "poles", 8, 2, 40, "Pole pairs affect electrical frequency and torque constant."),
    Parameter("rs", "Stator resistance Rs", "ohm", 0.3, 0.001, 100, "Causes voltage drop and copper loss, reducing voltage headroom."),
    Parameter("ld", "d-axis inductance Ld", "mH", 4, 0.01, 1000, "Affects field weakening and reluctance torque; Ld and Lq differ in salient machines."),
    Parameter("lq", "q-axis inductance Lq", "mH", 6, 0.01, 1000, "Affects q-axis voltage and reluctance torque, especially under high-speed voltage limits."),
    Parameter("flux", "Permanent magnet flux", "Wb", 0.12, 0.001, 10, "Higher flux increases torque constant but also high-speed back EMF."),
    Parameter("max_speed", "Maximum plotted speed", "rpm", 6000, 10, 100000, "Sets the plotted speed range; not a mechanical safety limit."),
)


def validate(values, specs):
    for spec in specs:
        value = values[spec.key]
        if not math.isfinite(value) or not spec.minimum <= value <= spec.maximum:
            raise ValueError(f"{spec.label} must be between {spec.minimum:g} and {spec.maximum:g}.")
    poles = values["poles"]
    if poles != int(poles) or int(poles) % 2:
        raise ValueError("Number of poles must be an even integer.")
    if "boost" in values and values["boost"] > values["voltage"]:
        raise ValueError("Low-frequency voltage boost cannot exceed rated line voltage.")


def vf_voltage(frequency, values):
    """Linear V/f with a low-speed boost and a rated-voltage clamp."""
    return min(values["voltage"], values["boost"] +
               (values["voltage"] - values["boost"]) * frequency / values["frequency"])


def induction_point(speed_rpm, values):
    """Per-phase equivalent circuit, star equivalent; return torque and line current."""
    f = values["command"]
    omega_e = 2 * math.pi * f
    omega_sync = 4 * math.pi * f / values["poles"]
    sync_rpm = omega_sync * 60 / (2 * math.pi)
    slip = max(0.0, (sync_rpm - speed_rpm) / sync_rpm)
    zs = complex(values["rs"], omega_e * values["lls"] / 1000)
    zm = complex(0, omega_e * values["lm"] / 1000)
    phase_voltage = vf_voltage(f, values) / math.sqrt(3)
    if slip < 1e-12:
        current = phase_voltage / (zs + zm)
        return 0.0, abs(current)
    zr = complex(values["rr"] / slip, omega_e * values["llr"] / 1000)
    parallel = zm * zr / (zm + zr)
    current = phase_voltage / (zs + parallel)
    rotor_current = current * zm / (zm + zr)
    torque = 3 * abs(rotor_current) ** 2 * (values["rr"] / slip) / omega_sync
    return torque, abs(current)


def induction_curves(values, count=201):
    validate(values, IM_PARAMETERS)
    sync_rpm = 120 * values["command"] / values["poles"]
    speeds = [sync_rpm * i / (count - 1) for i in range(count)]
    points = [induction_point(speed, values) for speed in speeds]
    fmax = max(values["frequency"], values["command"]) * 1.3
    frequencies = [fmax * i / (count - 1) for i in range(count)]
    return speeds, [p[0] for p in points], [p[1] for p in points], frequencies, [vf_voltage(f, values) for f in frequencies]


def pmsm_point(speed_rpm, values, steps=400):
    """Grid-search negative id and solve the voltage ellipse for maximum positive torque.

    Currents use peak dq convention. A missing operating point is returned as None.
    """
    pole_pairs = values["poles"] / 2
    omega = speed_rpm * 2 * math.pi / 60 * pole_pairs
    current = values["current"] * math.sqrt(2)
    limit = values["voltage"] * math.sqrt(2 / 3)
    r = values["rs"]
    ld, lq = values["ld"] / 1000, values["lq"] / 1000
    flux = values["flux"]
    best = None
    for i in range(steps + 1):
        d = -current * i / steps
        q_limit = math.sqrt(max(0.0, current * current - d * d))
        # (R*id - w*Lq*iq)^2 + (R*iq + w*(Ld*id + flux))^2 <= limit^2
        a = (omega * lq) ** 2 + r ** 2
        b = 2 * (-omega * lq * r * d + r * omega * (ld * d + flux))
        c = (r * d) ** 2 + (omega * (ld * d + flux)) ** 2 - limit ** 2
        discriminant = b * b - 4 * a * c
        if discriminant < 0:
            continue
        root = math.sqrt(discriminant)
        low, high = (-b - root) / (2 * a), (-b + root) / (2 * a)
        q = min(q_limit, high)
        if q < 0 or q < low:
            continue
        torque = 1.5 * pole_pairs * (flux + (ld - lq) * d) * q
        if torque < 0:
            continue
        vd = r * d - omega * lq * q
        vq = r * q + omega * (ld * d + flux)
        voltage_ll = math.hypot(vd, vq) * math.sqrt(3 / 2)
        if best is None or torque > best[0]:
            best = (torque, d / math.sqrt(2), q / math.sqrt(2), voltage_ll)
    return best


def pmsm_curves(values, count=201):
    validate(values, PMSM_PARAMETERS)
    speeds = [values["max_speed"] * i / (count - 1) for i in range(count)]
    points = [pmsm_point(speed, values) for speed in speeds]
    columns = [[p[i] if p is not None else None for p in points] for i in range(4)]
    return speeds, *columns
