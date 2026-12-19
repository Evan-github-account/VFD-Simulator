"""Read motor electrical data from LabVIEW Motor Info / Pr exports."""

import math
from pathlib import Path
from xml.etree import ElementTree as ET


def read_motor_config(path):
    path = Path(path)
    suffix = path.suffix.lower()
    if suffix not in (".im", ".spm", ".ipm", "._spm"):
        raise ValueError("Select an IM, SPM or IPM motor config.")
    data = path.read_bytes()
    try:
        text = data.decode("utf-8-sig")
    except UnicodeDecodeError:
        text = data.decode("cp950")
    try:
        root = ET.fromstring(text)
    except ET.ParseError as exc:
        raise ValueError(f"Invalid motor config XML: {exc}") from exc
    cluster = next((c for c in root.iter("Cluster") if c.findtext("Name", "").strip() == "Motor Info"), None)
    array = next((a for a in root.iter("Array") if a.findtext("Name") == "Pr"), None)
    if cluster is None or array is None:
        raise ValueError("Motor Info or Pr table is missing.")
    info = {c.findtext("Name"): c.findtext("Val") for c in cluster.findall("DBL")}
    cells = [c.findtext("Val", "").strip() for c in array.findall("String")]
    if [int(v.text) for v in array.findall("Dimsize")] != [len(cells) // 4, 4] or len(cells) % 4:
        raise ValueError("Invalid Pr table dimensions.")
    rows = {name: (unit, value) for name, _, unit, value in zip(*[iter(cells)] * 4)}

    def number(value, name):
        try:
            result = float(value)
        except (ValueError, TypeError):
            raise ValueError(f"Missing or invalid {name}.") from None
        if not math.isfinite(result):
            raise ValueError(f"Non-finite {name}.")
        return result

    def field(name, unit):
        actual, value = rows.get(name, (None, None))
        if actual != unit:
            raise ValueError(f"Missing {name} or unexpected unit (expected {unit}).")
        return number(value, name)

    poles = field("Poles", "pu.")
    if poles < 2 or poles % 2:
        raise ValueError("Pr Poles must be a positive even count.")
    notes = []
    if poles != number(info.get("Poles"), "Motor Info Poles"):
        notes.append(f"Pole counts differ: Motor Info={info['Poles']}, Pr={poles:g}. Using Pr.")
    motor = dict(poles=poles, rs=field("Stator Winding Resistance", "Ohm"))
    if suffix == ".im":
        lm = field("Magnetizing Inductance", "mH")
        motor.update(rated_voltage=number(info.get("Rated Voltage"), "Rated Voltage"),
                     rated_frequency=number(info.get("Rated Frequency"), "Rated Frequency"),
                     rr=field("Rotor Winding Resistance", "Ohm"), lm=lm,
                     lls=field("Stator Winding Inductance", "mH") - lm,
                     llr=field("Rotor Winding Inductance", "mH") - lm)
        return "IM", motor, notes
    motor.update(rated_speed=number(info.get("Rated Rpm"), "Rated Rpm"),
                 ld=field("d-axis Inductance", "mH"), lq=field("q-axis Inductance", "mH"))
    source = field("Back EMF Source", "pu.") if "Back EMF Source" in rows else 0
    if source == 1:
        ke = field("Back EMF constant (L-L)", "V/kRPM")
        motor["flux"] = ke / (math.sqrt(1.5) * math.tau * 1000 / 60 * poles / 2)
        notes.append("Ke is interpreted as line-line RMS volts per 1000 mechanical rpm. Verify this convention.")
    elif source == 0 and suffix != ".ipm" and motor["ld"] == motor["lq"]:
        amps = field("Rated Current", "A")
        if amps <= 0:
            raise ValueError("Rated Current must be positive to estimate magnet flux.")
        motor["flux"] = field("Rated Torque", "Nm") / (1.5 * poles / 2 * math.sqrt(2) * amps)
        notes.append("Flux estimated from rated torque and RMS current (id=0); not a measured flux.")
    else:
        raise ValueError("No supported flux source for this PM motor.")
    return "PMSM", motor, notes
