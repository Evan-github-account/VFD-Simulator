"""Switching-level drive simulator in the style of a HIL bench.

Educational model only: it is not a validated plant model or a firmware
simulation. States are integrated with a fixed step, SUBSTEPS per PWM period.
"""

import math
import time
from collections import deque

from vfd_sim.models.motor_models import Parameter

SQRT3 = math.sqrt(3.0)
HALF_SQRT3 = SQRT3 / 2
TWO_PI = 2 * math.pi
RPM_TO_RAD = TWO_PI / 60
SUBSTEPS = 16
LINE_RESISTANCE = 0.05     # ohm per phase (cables, transformer)
PRECHARGE_RESISTANCE = 20.0  # ohm, in series with the DC link until the bus is charged
PRECHARGE_ON, PRECHARGE_OFF = 0.50, 0.90   # bus voltage / nominal peak: insert / bypass the precharge resistor
LINE_ENVELOPE_TAU = 0.015   # s, line voltage changes (sag, recovery, setpoint) settle over about one cycle
BLEED_RESISTANCE = 50e3
COPPER_TEMP_COEFF = 0.00393  # per degree C, relative to 25 C
DEVICE_DROP = 1.2            # illustrative effective device drop, V
SWITCHING_TIME = 2e-7        # illustrative combined switching time, s

IM_MOTOR = (
    Parameter("rated_voltage", "Rated line voltage", "V RMS", 400, 50, 1000, "Nameplate voltage; sets the V/f curve and rated flux."),
    Parameter("rated_frequency", "Rated frequency", "Hz", 50, 10, 200, "Base frequency; above it the drive weakens the field."),
    Parameter("poles", "Number of poles", "poles", 4, 2, 16, "Must be even. Sets synchronous speed = 120 f / poles."),
    Parameter("rs", "Stator resistance Rs", "ohm", 0.6, 0.01, 20, "Low-speed voltage drop and copper loss."),
    Parameter("rr", "Rotor resistance Rr'", "ohm", 0.4, 0.01, 20, "Sets slip and the rotor time constant Lr/Rr."),
    Parameter("lls", "Stator leakage Lls", "mH", 3, 0.5, 50, "Leakage limits current rise and peak torque."),
    Parameter("llr", "Rotor leakage Llr'", "mH", 3, 0.5, 50, "Rotor leakage; with Lls forms the transient inductance."),
    Parameter("lm", "Magnetizing inductance Lm", "mH", 100, 10, 1500, "Sets magnetizing current; saturation is neglected."),
)

PMSM_MOTOR = (
    Parameter("rated_speed", "Rated speed", "rpm", 3000, 100, 10000, "Reference for ramp times."),
    Parameter("poles", "Number of poles", "poles", 8, 2, 32, "Must be even. Electrical speed = pole pairs x mechanical speed."),
    Parameter("rs", "Stator resistance Rs", "ohm", 0.3, 0.01, 20, "Voltage drop and copper loss."),
    Parameter("ld", "d-axis inductance Ld", "mH", 4, 0.5, 200, "d-axis current dynamics and field weakening."),
    Parameter("lq", "q-axis inductance Lq", "mH", 6, 0.5, 200, "q-axis current dynamics; Ld != Lq adds reluctance torque."),
    Parameter("flux", "Magnet flux linkage", "Wb", 0.12, 0.01, 2, "Torque per amp and back-EMF per speed."),
)

DRIVE = (
    Parameter("speed_cmd", "Speed command / limit", "rpm", 1200, 0, 6000,
              "Velocity mode: ramp target. Torque mode: SLAT speed limit. Position mode: profile max speed."),
    Parameter("load", "Load torque", "N.m", 5, 0, 60, "Friction-type load: opposes motion and holds at standstill."),
    Parameter("accel", "Acceleration time", "s", 2, 0.1, 20, "Time from zero to rated speed."),
    Parameter("decel", "Deceleration time", "s", 2, 0.1, 20, "Time from rated speed to zero. Short times regenerate."),
    Parameter("inertia", "Total inertia J", "kg.m2", 0.05, 0.005, 2, "Motor plus load inertia."),
    Parameter("friction", "Viscous friction", "N.m.s", 0.002, 0, 0.1, "Torque proportional to speed."),
    Parameter("em_brake_speed", "EM brake apply speed", "rpm", 30, 1, 200,
              "Ramp + EM brake: engage the mechanical brake only below this rotor speed."),
    Parameter("em_brake_torque", "EM brake torque", "N.m", 20, 0.1, 500,
              "Simplified mechanical friction and holding torque; independent of the drive current limit."),
    Parameter("em_brake_engage_time", "EM brake engage time", "s", 2, 0, 10,
              "Delay from the mechanical brake engage command until it is applied."),
    Parameter("em_brake_release_time", "EM brake release time", "s", 2, 0, 10,
              "Delay from the mechanical brake release command until it is released."),
    Parameter("ambient_temp", "Ambient temperature", "C", 25, -20, 80, "Thermal model ambient temperature."),
    Parameter("motor_thermal_r", "Motor thermal resistance", "C/W", 0.1, 0.001, 10,
              "Illustrative motor temperature rise per watt of modeled copper loss."),
    Parameter("motor_thermal_tau", "Motor thermal time constant", "s", 180, 0.1, 3600,
              "First-order motor heating and cooling time constant."),
    Parameter("igbt_thermal_r", "IGBT thermal resistance", "C/W", 0.5, 0.001, 10,
              "Illustrative inverter temperature rise per watt of modeled semiconductor loss."),
    Parameter("igbt_thermal_tau", "IGBT thermal time constant", "s", 30, 0.1, 3600,
              "First-order inverter heating and cooling time constant."),
    Parameter("motor_temp_limit", "Motor overtemperature", "C", 150, -20, 250,
              "Illustrative motor temperature trip threshold; not a safety setting."),
    Parameter("igbt_temp_limit", "IGBT overtemperature", "C", 125, -20, 200,
              "Illustrative inverter temperature trip threshold; not a safety setting."),
    Parameter("pm_flux_temp_coeff", "PM flux temperature coefficient", "%/C", -0.1, -0.5, 0,
              "Linear magnet-flux change per degree C relative to 25 C; an illustrative approximation."),
    Parameter("dc_brake_level", "DC brake current", "%", 10, 0, 100,
              "Stationary-axis DC injection as a percentage of the drive current limit; PM rotors may align or oscillate."),
    Parameter("dc_brake_time", "DC brake time", "s", 2, 0, 99.9,
              "Maximum DC injection time; the motor may coast after injection stops."),
    Parameter("speed_kp", "Speed loop Kp", "N.m.s/rad", 1, 0, 20, "FOC/DTC speed loop. Higher gain = faster, less damped."),
    Parameter("speed_ki", "Speed loop Ki", "N.m/rad", 8, 0, 200, "FOC/DTC speed loop. Removes steady-state speed error."),
    Parameter("current_bw", "Current loop bandwidth", "Hz", 100, 10, 1000, "Flux Vector only. Kp = L.wc, Ki = R.wc. Too high goes unstable."),
    Parameter("current_limit", "Current limit", "A peak", 25, 1, 200, "Vector current magnitude limit; frequency-method ramp hold level."),
    Parameter("torque_ref", "Torque reference", "N.m", 10, -100, 100,
              "Torque mode only. SLAT: min(Tref, speed regulator) for Tref >= 0, max() for Tref < 0."),
    Parameter("position_cmd", "Position command", "rev", 10, -1000, 1000, "Position mode only. Point-to-point target."),
    Parameter("pos_kp", "Position loop Kp", "1/s", 4, 0, 100, "Position mode only. Speed correction per position error."),
    Parameter("run_boost", "Run boost", "V RMS", 10, 0, 100, "V/Hz: voltage at 0 Hz at constant speed (IR compensation)."),
    Parameter("start_boost", "Start / accel boost", "V RMS", 15, 0, 100, "V/Hz Custom and Constant Torque: 0 Hz voltage while accelerating."),
    Parameter("break_voltage", "Break voltage", "V RMS", 60, 0, 1000, "V/Hz Custom curve: voltage at the break frequency."),
    Parameter("break_frequency", "Break frequency", "Hz", 5, 0, 200, "V/Hz Custom curve: corner frequency of the first segment."),
    Parameter("slip_comp_gain", "Slip compensation gain", "%", 100, 0, 200, "Estimated slip added to the output frequency (when enabled)."),
    Parameter("svc_boost_filter", "SVC boost filter", "ms", 100, 1, 500,
              "SVC: filter on the current used for IR compensation. Too short destabilizes the motor."),
    Parameter("obs_bw", "Observer bandwidth", "Hz", 20, 2, 200, "Sensorless Flux Vector: MRAS / PLL speed-estimator bandwidth."),
    Parameter("if_ramp_period", "Align ramp time", "s", 0, 0, 5,
              "Pole Align: time for the DC alignment current to rise. 0 = step (square current block)."),
    Parameter("if_align_hold", "Align hold time", "s", 0.4, 0, 5,
              "Pole Align: time the full DC current is held so the rotor settles on the current vector."),
    Parameter("ipd_current", "Six Pole pulse current", "%", 60, 10, 100,
              "Six Pole: target peak of each voltage pulse as % of current limit (pulse width is derived from Ld)."),
    Parameter("rotor_angle0", "Initial rotor angle (PM)", "deg", 75, 0, 359,
              "Electrical rotor angle at standstill. Unknown to a sensorless drive: Pole Align moves the rotor "
              "to 0 deg, Six Pole detects it without moving."),
    Parameter("if_current", "I/f start current", "%", 50, 5, 100, "PM I/f start: open-loop current as % of current limit."),
    Parameter("if_transition", "I/f transition speed", "%", 10, 1, 50, "PM I/f start: switch to the observer above this % of rated speed."),
    Parameter("if_hysteresis", "I/f hysteresis", "%", 3, 0, 20, "PM I/f start: return to I/f below (transition - hysteresis)."),
    Parameter("pwm_freq", "PWM frequency", "Hz", 2000, 1000, 16000, "Carrier frequency. Higher = less ripple, slower simulation."),
    Parameter("line_voltage", "AC line voltage", "V RMS", 480, 100, 760, "Three-phase supply, line to line. No-load DC bus = √2 x this."),
    Parameter("line_freq", "AC line frequency", "Hz", 60, 40, 70, "Supply frequency; 6-pulse bus ripple is at 6 x this."),
    Parameter("line_l", "Line inductance", "mH", 0.5, 0.05, 10, "Per-phase source/AC reactor inductance. Larger = smoother input current, more DC sag."),
    Parameter("sag_depth", "Line sag depth", "%", 30, 5, 100, "Voltage reduction applied by the Line sag fault."),
    Parameter("dc_cap", "DC bus capacitance", "uF", 680, 100, 5000, "Smaller capacitance = faster bus voltage swings."),
    Parameter("oc_level", "Overcurrent trip", "A peak", 45, 1, 400, "Instantaneous phase-current trip level."),
    Parameter("ov_pct", "Overvoltage (+)", "%", 19.3, 0, 100, "Trip above nominal DC bus plus this percentage."),
    Parameter("uv_pct", "Undervoltage (-)", "%", 41.1, 0, 100, "Trip while modulating below nominal DC bus minus this percentage."),
    Parameter("brake_pct", "Brake chopper on (+)", "%", 12, 0, 100, "Chopper turns on above nominal DC bus plus this percentage."),
    Parameter("brake_r", "Brake resistor", "ohm", 40, 5, 500, "Lower resistance absorbs more regenerative power."),
    Parameter("fs_delay", "Flying start delay", "s", 0.2, 0, 3, "Gates stay off before speed detection begins."),
    Parameter("fs_threshold", "Zero-speed threshold", "rpm", 30, 0, 500, "Detected speed below this starts from zero."),
    Parameter("fs_sweep_time", "Sweep time (IM)", "s", 1.5, 0.2, 10, "Time to sweep frequency from maximum to zero."),
    Parameter("fs_level", "Search voltage (IM)", "%", 25, 5, 100, "Sweep voltage as % of the V/f voltage."),
    Parameter("prespin", "Pre-spin speed", "rpm", 1000, 0, 6000, "Speed applied by the Spin Rotor button."),
)

FAULTS = ("phase_a_open", "power_loss", "line_sag", "input_phase_loss", "load_jam", "sensor_offset")
JAM_TORQUE = 80.0
SENSOR_OFFSET = 3.0
BUS_KP = 80.0      # rpm/s per volt above the regulation level
BUS_KI = 4000.0    # rpm/s^2 per volt
BUS_MARGIN_RPM = 5.0
OBS_WC = TWO_PI * 1.0   # low-frequency correction of the voltage-model flux integrators (rad/s)
SVC_IR_GAIN = 0.95      # IR compensation slightly below Rs keeps the positive-feedback loop stable
FS_SEARCH_CURRENT = 0.3  # IM speed search current limit, per unit of rated magnetizing current
FS_SEARCH_TAU = 0.05     # s, search-voltage regulation time constant
FS_MIN_FREQ = 0.05       # per unit of rated frequency: speed-search results below this are treated as zero

# Control structure, following the drive object model:
#   Control method: Frequency (V/Hz, Sensorless Vector) or Vector (Flux Vector)
#   Feedback (Flux Vector): encoder or sensorless; Control mode: velocity, torque, position.
METHODS = {"VHZ": "Frequency: V/Hz", "SVC": "Frequency: Sensorless Vector",
           "FV": "Vector: Flux Vector (FOC)", "DTC": "Direct Torque Control (DTC)"}
DTC_SAMPLE_HZ = 16000
DTC_VECTORS = ((1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 1, 1), (0, 0, 1), (1, 0, 1))
FEEDBACKS = {"ENCODER": "Encoder", "SENSORLESS": "Sensorless (observer)"}
MODES = {"VELOCITY": "Velocity", "TORQUE": "Torque (SLAT)", "POSITION": "Position (PTP)"}
VHZ_CURVES = {"CT": "Constant torque (linear)", "VT": "Variable torque (fan/pump)", "CUSTOM": "Custom (boost + break point)"}
PWM_METHODS = ("SVPWM", "Sine PWM (SPWM)", "DPWM-MIN", "DPWM-MAX")
STOP_MODES = ("RAMP", "COAST", "DC_BRAKE", "RAMP_EM_BRAKE")
# PM sensorless start alignment (Motor Alignment Method, static types)
PM_ALIGN = {"POLE_ALIGN": "Static, Pole Align (DC current)", "SIX_POLE": "Static, Six Pole (voltage pulses)"}
START_PHASE_CODE = {"IPD": 1.0, "ALIGN": 2.0, "IF": 3.0}
PM_SAT = 0.3                 # Ld reduction per unit of extra d-axis flux (magnet saturation, polarity sensitive)
IPD_PULSE_PERIODS = 4        # PWM periods per Six Pole voltage pulse
IPD_REST_PERIODS = 3
IPD_ANGLES = tuple(math.radians(a) for a in (0, 180, 60, 240, 120, 300))  # opposite pairs cancel rotor torque

# Record layout; one tuple is stored per scope sample.
CHANNELS = (
    "t", "ia", "ib", "ic", "speed", "speed_ref", "speed_est", "te", "te_ref", "load",
    "id_ref", "id", "iq_ref", "iq", "vd", "vq", "vmax", "vdc", "vab", "vab_avg",
    "ea", "eb", "flux1", "flux2", "flux3", "p_dc", "p_mech", "brake",
    "pos", "pos_ref", "angle_err", "start_phase", "iin_a", "iin_b", "iin_c", "v_rect", "ia_measured",
    "efficiency", "power_factor", "slip_rpm", "torque_limit", "igbt_temp", "motor_temp",
    "brake_power", "brake_energy", "current_thd_est", "voltage_thd_est", "thermal_load",
    "em_brake_power", "em_brake_energy", "em_brake",
)
INDEX = {name: i for i, name in enumerate(CHANNELS)}

STATE_TEXT = {
    "STOPPED": "Stopped", "FS_WAIT": "Flying start: delay", "FS_DETECT": "Flying start: back-EMF detection",
    "FS_SWEEP": "Flying start: frequency sweep", "FS_RECOVER": "Flying start: voltage recovery",
    "MAGNETIZING": "Magnetizing", "RUNNING": "Running", "STOPPING": "Stopping",
    "DC_BRAKE": "DC braking", "EM_WAIT": "Waiting for EM brake speed",
    "EM_ENGAGING": "EM brake engaging", "EM_RELEASING": "EM brake releasing",
    "EM_BRAKE": "EM brake engaged", "TRIPPED": "TRIPPED",
}


def _check(specs, values):
    for spec in specs:
        value = values[spec.key]
        if not math.isfinite(value) or not spec.minimum <= value <= spec.maximum:
            raise ValueError(f"{spec.label} must be between {spec.minimum:g} and {spec.maximum:g}.")
    if "poles" in values and (values["poles"] != int(values["poles"]) or int(values["poles"]) % 2):
        raise ValueError("Number of poles must be an even integer.")


def _wrap(angle):
    return (angle + math.pi) % TWO_PI - math.pi


class HilEngine:
    def __init__(self, motor_type="IM", control="VF", feedback="ENCODER", mode="VELOCITY"):
        self.drive = {p.key: float(p.default) for p in DRIVE}
        self.motors = {"IM": {p.key: float(p.default) for p in IM_MOTOR},
                       "PMSM": {p.key: float(p.default) for p in PMSM_MOTOR}}
        self.faults = {name: False for name in FAULTS}
        self.flying_start = True
        self.brake_enabled = True
        self.field_weakening = True
        self.coast_stop = False
        self.stop_mode = "RAMP"
        self.vhz_curve = "CT"
        self.pwm_method = "SVPWM"
        self.slip_comp = True
        self.svc_economizer = False
        self.if_enable = True
        self.dc_brake_auto = False
        self.thermal_protection = True
        self.pm_align = "POLE_ALIGN"
        self.ipd_result = None
        self.record_interval = 2e-4
        self.records = deque(maxlen=20000)
        self.pos = 0.0
        self.configure(motor_type, control, feedback, mode)

    # ----- configuration -------------------------------------------------
    def configure(self, motor_type, method="VHZ", feedback="ENCODER", mode="VELOCITY"):
        """Select motor and control structure. 'VF' and 'FOC' are accepted as aliases."""
        method = {"VF": "VHZ", "FOC": "FV"}.get(method, method)
        if motor_type not in ("IM", "PMSM"):
            raise ValueError("Unknown motor type.")
        if method not in METHODS or feedback not in FEEDBACKS or mode not in MODES:
            raise ValueError("Unknown control method, feedback or mode.")
        if motor_type == "PMSM" and method not in ("FV", "DTC"):
            raise ValueError("PM motors require FOC or DTC.")
        if mode != "VELOCITY" and method not in ("FV", "DTC"):
            raise ValueError("Torque and position modes require FOC or DTC.")
        if method == "DTC" and feedback != "ENCODER":
            raise ValueError("This DTC model requires encoder feedback.")
        if mode == "POSITION" and feedback != "ENCODER":
            raise ValueError("Position mode requires encoder feedback.")
        self.motor_type, self.method, self.mode = motor_type, method, mode
        self.feedback = feedback if method in ("FV", "DTC") else "SENSORLESS"
        self.motor = self.motors[motor_type]
        self._derive()
        self.reset()

    @property
    def control(self):
        return "FOC" if self.method == "FV" else "DTC" if self.method == "DTC" else "VF"

    @property
    def sensorless(self):
        return self.method == "FV" and self.feedback == "SENSORLESS"

    def set_drive(self, key, value):
        trial = dict(self.drive, **{key: float(value)})
        _check(DRIVE, trial)
        self._derive(drive=trial)
        self.drive = trial
        if key == "rotor_angle0" and self.motor_type == "PMSM" and not self.gates and self.w == 0.0:
            self.theta = _wrap(math.radians(trial[key]))

    def set_motor(self, key, value):
        if self.state not in ("STOPPED", "TRIPPED"):
            raise ValueError("Stop the drive before changing motor parameters.")
        trial = dict(self.motor, **{key: float(value)})
        _check(IM_MOTOR if self.motor_type == "IM" else PMSM_MOTOR, trial)
        self._derive(motor=trial)
        self.motor.update(trial)

    def load_motor(self, motor_type, values):
        if self.state != "STOPPED":
            raise ValueError("Stop the drive and clear any trip before loading a motor.")
        if motor_type not in self.motors:
            raise ValueError("Unknown motor type.")
        _check(IM_MOTOR if motor_type == "IM" else PMSM_MOTOR, values)
        self._derive(motor=values, motor_type=motor_type)
        self.motors[motor_type].update(values)
        method = "FV" if motor_type == "PMSM" and self.method != "DTC" else self.method
        feedback = "ENCODER" if method != self.method else self.feedback
        self.configure(motor_type, method, feedback, self.mode)

    def _derive(self, motor=None, drive=None, motor_type=None):
        """Precompute constants and reject numerically unstable step sizes."""
        m = motor or self.motor
        d = drive or self.drive
        ts = 1.0 / (DTC_SAMPLE_HZ if self.method == "DTC" else d["pwm_freq"])
        dt = ts / SUBSTEPS
        k = {"ts": ts, "dt": dt, "pp": m["poles"] / 2}
        nominal = math.sqrt(2) * d["line_voltage"]
        k.update(v_nominal=nominal, ov_level=nominal * (1 + d["ov_pct"] / 100),
                 uv_level=nominal * (1 - d["uv_pct"] / 100), brake_on=nominal * (1 + d["brake_pct"] / 100))
        if (motor_type or self.motor_type) == "IM":
            lm, ls, lr = m["lm"] / 1e3, (m["lm"] + m["lls"]) / 1e3, (m["lm"] + m["llr"]) / 1e3
            sig = ls - lm * lm / lr
            k.update(lm=lm, ls=ls, rr=m["rr"], kr=lm / lr, tau_r=lr / m["rr"], sig=sig, rsig=m["rs"] + (lm / lr) ** 2 * m["rr"],
                     rs=m["rs"], w_base=TWO_PI * m["rated_frequency"],
                     rated_rpm=120 * m["rated_frequency"] / m["poles"])
            k["psi_rated"] = 0.95 * m["rated_voltage"] * math.sqrt(2 / 3) / k["w_base"]
            if dt * k["rsig"] / sig > 0.2:
                raise ValueError("Leakage inductance too small for this PWM frequency (numerical stability).")
        else:
            k.update(rs=m["rs"], ld=m["ld"] / 1e3, lq=m["lq"] / 1e3, flux=m["flux"], rated_rpm=m["rated_speed"])
            if dt * m["rs"] / min(k["ld"], k["lq"]) > 0.2:
                raise ValueError("Inductance too small for this PWM frequency (numerical stability).")
        if dt > math.sqrt(2 * d["line_l"] * 1e-3 * d["dc_cap"] * 1e-6):
            raise ValueError("Line inductance and DC capacitance too small for this PWM frequency (numerical stability).")
        self.k = k
        # Each substep covers a carrier band [lo, lo + width]; the switch on-fraction within
        # the band is exact, so volt-seconds are preserved without duty quantization.
        half = SUBSTEPS // 2
        width = 1.0 / half
        lows = [i * width for i in range(half)]
        self.carrier = [(lo, width) for lo in lows + lows[::-1]]

    # ----- commands ------------------------------------------------------
    def reset(self):
        self.t = 0.0
        self.w = 0.0
        self.theta = _wrap(math.radians(self.drive["rotor_angle0"])) if self.motor_type == "PMSM" else 0.0
        self.i1 = self.i2 = 0.0      # IM: alpha/beta current; PMSM: d/q current
        self.p1 = self.p2 = 0.0      # IM rotor flux alpha/beta
        self.vdc = math.sqrt(2) * self.drive["line_voltage"]
        self.line_angle = 0.0
        self.v_line_pk = self.vdc
        self.i_line = 0.0
        self.v_rect = self.vdc
        self.line_pair = None        # (phase at the top of the bridge, phase at the bottom) while conducting
        self.precharge = False
        self.open_circuit = True
        self.brake_on = False
        self.te = 0.0
        self.ea = self.eb = 0.0
        self.p_dc = 0.0
        self.state = "STOPPED"
        self.last_stop_mode = None
        self.fault = ""
        self.trip_snapshot = None
        self.detected_rpm = None
        self._fs_theta = None
        self.pos = 0.0
        self._rec_count = 0
        self.igbt_temp = self.drive["ambient_temp"]
        self.motor_temp = self.drive["ambient_temp"]
        self.thermal_load = 0.0
        self._mean_i_sq = self._mean_v_sq = self._mean_electric_power = self._mean_mech_power = 0.0
        self._measurement_time = 0.0
        self.brake_energy = 0.0
        self.em_brake_energy = 0.0
        self.em_brake_applied = False
        self.em_brake_timer = 0.0
        self.dc_brake_timer = 0.0
        self.records.clear()
        self._reset_control()

    def _reset_control(self):
        self.gates = False
        self.duty = (0.5, 0.5, 0.5)
        self.v_app = (0.0, 0.0)
        self.ramp = 0.0
        self.f_out = 0.0
        self.angle = 0.0
        self.speed_int = 0.0
        self.int_d = self.int_q = 0.0
        self.id_fw = 0.0
        self.psi_est = 0.0
        self.recovery = 1.0
        self.timer = 0.0
        self.bus_limited = False
        self.bus_int = 0.0
        self.i_filt = 0.0
        self.phase_filt = [0.0, 0.0, 0.0]
        self.phase_timer = 0.0
        # Frequency-method state
        self._accel = False
        self.te_est = 0.0
        self.slip_hz = 0.0
        self.svc_id = self.svc_iq = 0.0
        self.econ = 1.0
        self.dtc_flux_up = True
        # Position profile
        self.pos_ref = self.pos
        self.prof_v = 0.0
        # Sensorless observers and PM I/f start
        self._reset_observer(0.0)
        self.if_phase = "CLOSED"
        self.if_angle = 0.0
        self.sig = dict(speed_ref=0.0, speed_est=0.0, te_ref=None, id_ref=None, id=0.0, iq_ref=None, iq=0.0,
                        vd=0.0, vq=0.0, vmax=self.pwm_voltage_limit(self.vdc), vab_avg=0.0, psi_ref=None, psi_est=None,
                        pos_ref=None, angle_err=None)

    def _reset_observer(self, rpm, theta=0.0):
        self.w_est = rpm * RPM_TO_RAD
        self.w_est_raw = self.w_est
        self.obs_int = self.k["pp"] * self.w_est
        self.or1 = self.or2 = 0.0          # IM current-model rotor flux
        self.th_est = theta                # PM estimated electrical angle
        if self.motor_type == "PMSM":
            self.os1, self.os2 = self.k["flux"] * math.cos(theta), self.k["flux"] * math.sin(theta)
        else:
            self.os1 = self.os2 = 0.0      # stator flux (voltage model)
        self._obs_i = None

    def start(self):
        if self.state == "TRIPPED":
            raise ValueError("Drive is tripped. Press Fault Reset first.")
        if self.state != "STOPPED":
            return
        self.last_stop_mode = None
        if self.em_brake_applied and self.drive["em_brake_release_time"] > 0:
            self.em_brake_timer = 0.0
            self.state = "EM_RELEASING"
            return
        self._start_released()

    def _start_released(self):
        self.em_brake_applied = False
        self._reset_control()
        self._fs_theta = None
        if self.method == "DTC":
            self._begin_run(self._fb_rpm())
        elif self.flying_start:
            self.state, self.timer = "FS_WAIT", 0.0
            self.detected_rpm = None
        else:
            self._begin_run(0.0)

    def stop(self):
        if self.state in ("STOPPED", "TRIPPED", "EM_WAIT", "EM_ENGAGING", "EM_BRAKE"):
            return
        if self.state == "EM_RELEASING":
            self.last_stop_mode = "RAMP_EM_BRAKE"
            self._disable("STOPPED")
            return
        self.last_stop_mode = self.stop_mode
        if self.stop_mode == "RAMP_EM_BRAKE" and (self.state.startswith("FS") or self.state == "MAGNETIZING"
                                                   or self.if_phase in ("ALIGN", "IPD")):
            self._finish_ramp_stop()
        elif (self.stop_mode == "COAST" or self.coast_stop or self.state.startswith("FS")
              or self.state == "MAGNETIZING" or (self.if_phase == "ALIGN" and self.stop_mode != "DC_BRAKE")):
            self.last_stop_mode = "COAST"
            self._disable("STOPPED")
        elif self.stop_mode == "DC_BRAKE":
            self.dc_brake_timer = 0.0
            self.int_d = self.int_q = 0.0
            self.if_phase = "CLOSED"
            self.state = "DC_BRAKE"
            self.gates, self.open_circuit = True, False
        elif self.stop_mode == "RAMP_EM_BRAKE":
            if self.method in ("FV", "DTC") and self.mode != "VELOCITY":
                self.ramp = self._fb_rpm()
            self.state = "STOPPING"
        else:
            if self.method in ("FV", "DTC") and self.mode != "VELOCITY":
                # Torque/position modes stop with the velocity ramp from the present speed.
                self.ramp = self._fb_rpm()
            self.state = "STOPPING"

    def fault_reset(self):
        if self.state == "TRIPPED":
            self.state, self.fault = "STOPPED", ""

    def spin(self, rpm):
        if self.gates:
            raise ValueError("Spin Rotor is only available while the inverter is off.")
        if self.em_brake_applied:
            raise ValueError("The EM brake is applied; reset the simulation before spinning the rotor.")
        self.w = rpm * RPM_TO_RAD

    def _fb_rpm(self):
        return (self.w_est if self.sensorless else self.w) / RPM_TO_RAD

    def _begin_run(self, rpm):
        self.ramp = rpm
        self.speed_int = 0.0
        self.int_d = self.int_q = 0.0
        self.gates, self.open_circuit = True, False
        self.v_app = (0.0, 0.0)
        self.pos_ref, self.prof_v = self.pos, rpm
        theta = self._fs_theta if self._fs_theta is not None else 0.0
        self._reset_observer(rpm, theta)
        self.if_phase = "CLOSED"
        if self.method == "DTC":
            self.state = "RUNNING"
        elif self.method != "FV":
            self.f_out = rpm * self.motor["poles"] / 120
            standing = self.method == "SVC" and abs(rpm) < self.drive["fs_threshold"]
            self.state, self.timer = ("MAGNETIZING" if standing else "RUNNING"), 0.0
        elif self.motor_type == "IM":
            self.state, self.timer = "MAGNETIZING", 0.0
        else:
            self.angle = 0.0
            self.state = "RUNNING"
            if self.sensorless and self.if_enable and abs(rpm) < self.drive["fs_threshold"]:
                self.if_angle, self.timer = 0.0, 0.0
                if self.pm_align == "SIX_POLE":
                    self.if_phase, self.ipd_result = "IPD", None
                    self._ipd = {"k": 0, "n": 0, "stage": "PULSE", "peaks": []}
                else:
                    self.if_phase = "ALIGN"

    def _disable(self, state, fault=""):
        self.gates = False
        self.state = state
        if fault:
            self.fault = fault
        self.open_circuit = self._phase_currents_zero()

    def _phase_currents_zero(self):
        return abs(self.i1) < 1e-6 and abs(self.i2) < 1e-6

    def _finish_ramp_stop(self):
        if self.last_stop_mode != "RAMP_EM_BRAKE":
            self._disable("STOPPED")
        elif abs(self.w / RPM_TO_RAD) <= self.drive["em_brake_speed"]:
            self._apply_em_brake()
        else:
            self._disable("EM_WAIT")

    def _apply_em_brake(self):
        self.em_brake_timer = 0.0
        self.state = "EM_ENGAGING"
        if self.if_phase != "CLOSED":
            self._disable("EM_ENGAGING")
        if self.drive["em_brake_engage_time"] == 0:
            self.em_brake_applied = True
            self._disable("EM_BRAKE")

    def _bus_level(self):
        k = self.k
        scale = self.drive["line_voltage"] / 480
        if self.brake_enabled:
            return min(k["brake_on"] + 25 * scale, k["ov_level"] - 15 * scale)
        return k["ov_level"] - 80 * scale

    def _trip(self, text, channel, value, threshold, unit):
        if self.state == "TRIPPED":
            return
        self.last_stop_mode = None
        # Freeze the last 80 ms and collect another 20 ms without stopping the plant.
        self.trip_snapshot = dict(t=self.t, fault=text, state=self.state, method=self.method,
                                 phase=self.if_phase if self.gates and self.if_phase != "CLOSED" else None,
                                 channel=channel, value=value, threshold=threshold, unit=unit,
                                 rows=[r for r in self.records if r[0] >= self.t - 0.08])
        self._disable("TRIPPED", text)

    # ----- simulation ----------------------------------------------------
    def advance(self, sim_seconds, wall_budget=0.03):
        """Advance by up to sim_seconds, stopping early when wall_budget expires."""
        start, target = time.perf_counter(), self.t + sim_seconds
        count = 0
        while self.t < target:
            self._period()
            count += 1
            if count % 8 == 0 and time.perf_counter() - start > wall_budget:
                break
        return count

    def _period(self):
        self._control()
        w0 = self.w
        if self.motor_type == "IM":
            self._plant_im()
        else:
            self._plant_pmsm()
        self.pos += 0.5 * (w0 + self.w) * self.k["ts"] / TWO_PI
        self.t += self.k["ts"]

    def _measure(self):
        if self.motor_type == "IM":
            ial, ibe = self.i1, self.i2
        else:
            c, s = math.cos(self.theta), math.sin(self.theta)
            ial, ibe = self.i1 * c - self.i2 * s, self.i1 * s + self.i2 * c
        ia = self._measured_a(ial)
        ib = -0.5 * ial + HALF_SQRT3 * ibe
        ic = -0.5 * ial - HALF_SQRT3 * ibe
        return ia, ib, ic, (2 * ia - ib - ic) / 3, (ib - ic) / SQRT3

    def _measured_a(self, ia):
        return ia + (SENSOR_OFFSET if self.faults["sensor_offset"] else 0.0)

    def _control(self):
        k, d, m = self.k, self.drive, self.motor
        ts = k["ts"]
        ia, ib, ic, ial, ibe = self._measure()
        rpm = self.w / RPM_TO_RAD
        vdc = self.vdc
        vmax = self.pwm_voltage_limit(vdc)
        sig = self.sig
        sig["vmax"] = vmax

        if self.gates:
            if max(abs(ia), abs(ib), abs(ic)) > d["oc_level"]:
                currents = (ia, ib, ic)
                idx = max(range(3), key=lambda i: abs(currents[i]))
                return self._trip("Overcurrent", f"|i{'abc'[idx]}| measured", abs(currents[idx]), d["oc_level"], "A pk")
            if vdc < k["uv_level"]:
                return self._trip("DC bus undervoltage", "Vdc", vdc, k["uv_level"], "V")
            self._phase_loss_check(ia, ib, ic, ts)
            if self.state == "TRIPPED":
                return
        if vdc > k["ov_level"]:
            self._trip("DC bus overvoltage", "Vdc", vdc, k["ov_level"], "V")
            return self._gates_off_signals(rpm)
        if self.thermal_protection:
            if self.motor_temp >= d["motor_temp_limit"]:
                self._trip("Motor overtemperature", "Motor temperature", self.motor_temp,
                           d["motor_temp_limit"], "C")
                return self._gates_off_signals(rpm)
            if self.igbt_temp >= d["igbt_temp_limit"]:
                self._trip("IGBT overtemperature", "IGBT temperature", self.igbt_temp,
                           d["igbt_temp_limit"], "C")
                return self._gates_off_signals(rpm)

        state = self.state
        if state == "EM_WAIT" and abs(rpm) <= d["em_brake_speed"]:
            self._apply_em_brake()
            return self._gates_off_signals(rpm)
        if state in ("EM_ENGAGING", "EM_RELEASING"):
            self.em_brake_timer += ts
            if state == "EM_ENGAGING" and self.em_brake_timer >= d["em_brake_engage_time"]:
                self.em_brake_applied = True
                self._disable("EM_BRAKE")
                return self._gates_off_signals(rpm)
            elif state == "EM_RELEASING" and self.em_brake_timer >= d["em_brake_release_time"]:
                self._start_released()
                return self._gates_off_signals(rpm)
            if not self.gates:
                return self._gates_off_signals(rpm)
        if state == "DC_BRAKE":
            self.dc_brake_timer += ts
            if (self.dc_brake_timer >= d["dc_brake_time"] or
                    (self.dc_brake_auto and self.dc_brake_timer >= 0.1 and abs(rpm) < d["fs_threshold"])):
                self._disable("STOPPED")
                return self._gates_off_signals(rpm)
            self._dc_brake_control(ial, ibe, ts, vmax)
            return
        if state == "FS_WAIT":
            self.timer += ts
            if self.timer >= d["fs_delay"]:
                self.timer = 0.0
                if self.motor_type == "PMSM":
                    self.state, self._fs_angle, self._fs_sum, self._fs_mag = "FS_DETECT", None, 0.0, 0.0
                else:
                    self._start_sweep()
            return self._gates_off_signals(rpm)
        if state == "FS_DETECT":
            return self._fs_detect(ts, rpm)
        if not self.gates:
            return self._gates_off_signals(rpm)

        cmd = 0.0 if state in ("STOPPING", "EM_ENGAGING") else d["speed_cmd"]
        self.i_filt += (math.hypot(ial, ibe) - self.i_filt) * min(1.0, ts / 0.005)
        if self.method == "VHZ" or state in ("FS_SWEEP", "FS_RECOVER"):
            v_al, v_be = self._vf(cmd, ial, ibe, ts, vmax)
        elif self.method == "SVC":
            v_al, v_be = self._svc(cmd, ial, ibe, ts, vmax)
        elif self.method == "DTC":
            return self._dtc(cmd, rpm, ial, ibe, ts)
        else:
            if self.sensorless:
                self._observe(ial, ibe, ts)
            v_al, v_be = self._foc(cmd, rpm, ial, ibe, ts, vmax)
        if self.gates:
            self._set_duties(v_al, v_be, vdc)

    def _gates_off_signals(self, rpm):
        sig = self.sig
        _, _, _, ial, ibe = self._measure()
        # With control disabled there is no active d/q frame for residual current.
        current = 0.0 if math.hypot(ial, ibe) < 1e-6 else None
        sig.update(speed_ref=None, te_ref=None, id_ref=None, iq_ref=None, id=current, iq=current,
                   vd=0.0, vq=0.0, psi_ref=None, psi_est=None, speed_est=None,
                   pos_ref=None, angle_err=None)

    def _dc_brake_control(self, ial, ibe, ts, vmax):
        k, d = self.k, self.drive
        wc = TWO_PI * d["current_bw"]
        ref = d["dc_brake_level"] * d["current_limit"] / 100
        ea, eb = ref - ial, -ibe
        inductance = k["sig"] if self.motor_type == "IM" else min(k["ld"], k["lq"])
        resistance = k["rsig"] if self.motor_type == "IM" else k["rs"]
        va, vb = inductance * wc * ea + self.int_d, inductance * wc * eb + self.int_q
        mag = math.hypot(va, vb)
        limit = 0.98 * vmax
        if mag > limit:
            va, vb = va * limit / mag, vb * limit / mag
        else:
            self.int_d += resistance * wc * ea * ts
            self.int_q += resistance * wc * eb * ts
        self.sig.update(speed_ref=None, te_ref=None, id_ref=ref, iq_ref=0.0, id=ial, iq=ibe,
                        vd=va, vq=vb, psi_ref=None, psi_est=None, speed_est=None,
                        pos_ref=None, angle_err=None)
        self._set_duties(va, vb, self.vdc)

    def _phase_loss_check(self, ia, ib, ic, ts):
        alpha = min(1.0, ts / 0.04)
        f = self.phase_filt
        for i, value in enumerate((ia, ib, ic)):
            f[i] += (abs(value) - f[i]) * alpha
        electrical_hz = abs(self.w * self.k["pp"] / TWO_PI if self.method in ("FV", "DTC") else self.f_out)
        if electrical_hz > 5 and max(f) > 2 and min(f) < 0.1 * max(f):
            self.phase_timer += ts
            if self.phase_timer > 0.2:
                self._trip("Output phase loss", f"|i{'abc'[f.index(min(f))]}| filtered", min(f), 0.1 * max(f), "A")
        else:
            self.phase_timer = 0.0

    def pwm_voltage_limit(self, vdc):
        if self.method == "DTC":
            return 2 * vdc / 3
        return vdc / (2 if self.pwm_method == "Sine PWM (SPWM)" else SQRT3)

    def _set_duties(self, v_al, v_be, vdc):
        va = v_al
        vb = -0.5 * v_al + HALF_SQRT3 * v_be
        vc = -0.5 * v_al - HALF_SQRT3 * v_be
        phases = va, vb, vc
        if self.pwm_method == "DPWM-MIN":
            base, offset = 0.0, -min(phases)
        elif self.pwm_method == "DPWM-MAX":
            base, offset = 1.0, -max(phases)
        elif self.pwm_method == "Sine PWM (SPWM)":
            base, offset = 0.5, 0.0
        else:
            base, offset = 0.5, -(max(phases) + min(phases)) / 2
        inv = 1.0 / vdc if vdc > 1 else 0.0
        self.duty = tuple(min(1.0, max(0.0, base + (v + offset) * inv)) for v in phases)
        da, db, dc = self.duty
        self.v_app = (vdc * (2 * da - db - dc) / 3, vdc * (db - dc) / SQRT3)
        self.sig["vab_avg"] = (da - db) * vdc

    def _ramp(self, target, rpm_per_s_up, rpm_per_s_down, ts, hold=False):
        if hold:
            return
        delta = target - self.ramp
        rising = abs(target) > abs(self.ramp) and target * self.ramp >= 0
        step = (rpm_per_s_up if rising else rpm_per_s_down) * ts
        self.ramp += max(-step, min(step, delta))

    def _ramp_regulated(self, cmd, ts, hold_accel=False):
        """Speed ramp with a DC-bus regulator (PI on Vdc) that slows deceleration."""
        d = self.drive
        per_s = self.k["rated_rpm"]
        accelerating = abs(cmd) > abs(self.ramp) and cmd * self.ramp >= 0
        err = self.vdc - (self._bus_level() - 20)
        if accelerating or (err <= 0 and self.bus_int <= 0):
            self.bus_int, lift = 0.0, 0.0
        else:
            self.bus_int = max(0.0, self.bus_int + BUS_KI * err * ts)
            lift = max(0.0, BUS_KP * err + self.bus_int)
        self.bus_limited = lift > 0
        if not (accelerating and hold_accel):
            self._ramp(cmd, per_s / d["accel"], per_s / d["decel"], ts)
        if lift and self.ramp:
            self.ramp += math.copysign(lift * ts, self.ramp)
            # At most hold the frequency at rotor speed (zero regeneration); never motor the load back up.
            ceiling = abs(self._fb_rpm()) + BUS_MARGIN_RPM
            if abs(self.ramp) > ceiling:
                self.ramp = math.copysign(ceiling, self.ramp)
                self.bus_int = min(self.bus_int, lift)
        return accelerating

    # ----- V/f -----------------------------------------------------------
    def _start_sweep(self):
        m = self.motor
        self.state = "FS_SWEEP"
        self.f_out = 1.2 * max(m["rated_frequency"], self.drive["speed_cmd"] * m["poles"] / 120)
        self._sweep_rate = self.f_out / self.drive["fs_sweep_time"]
        self._p_gap = 0.0
        self._amp = 0.0
        self.sig["id"] = 0.0
        self.i_filt, self.timer = 0.0, 0.0
        # Begin with a fraction of the search voltage; the current-limited search raises it (see _vf).
        self.recovery = 0.1 * self.drive["fs_level"] / 100
        self.gates, self.open_circuit = True, False

    def _vf_voltage(self, f, accelerating=False):
        """V/Hz curve (RMS line volts -> peak phase volts)."""
        m, d = self.motor, self.drive
        vr, fr, x = m["rated_voltage"], m["rated_frequency"], abs(f)
        run = min(d["run_boost"], vr)
        boost = min(d["start_boost"], vr) if accelerating else run
        if self.vhz_curve == "VT":
            v = run + (vr - run) * (x / fr) ** 2
        elif self.vhz_curve == "CUSTOM":
            fb = min(d["break_frequency"], 0.99 * fr)
            vb = min(d["break_voltage"], vr)
            if x < fb:
                v = boost + (vb - boost) * x / fb
            else:
                v = vb + (vr - vb) * (x - fb) / (fr - fb)
        else:
            v = boost + (vr - boost) * x / fr
        return min(vr, max(0.0, v)) * math.sqrt(2 / 3)

    def _freq_path(self, cmd, ts):
        """Frequency methods: ramp, current-limit hold, bus regulation and slip compensation."""
        m, d = self.motor, self.drive
        over_current = self.i_filt > d["current_limit"]
        accelerating = self._ramp_regulated(cmd, ts, hold_accel=over_current)
        self._accel = accelerating and not over_current
        if not accelerating and over_current:
            # Current limit while decelerating: pull the output frequency back toward rotor speed.
            self.ramp += (self.w / RPM_TO_RAD - self.ramp) * min(1.0, ts / 0.004)
        if self.state == "STOPPING" and abs(self.ramp) < 1e-9:
            self._finish_ramp_stop()
            return False
        self.f_out = self.ramp * m["poles"] / 120 + self.slip_hz
        return True

    def _update_slip(self, te_est, psi_r, ts):
        """Estimated slip: w_sl = Rr * Te / (1.5 * pp * psi_r^2), scaled by the gain."""
        k, d = self.k, self.drive
        self.te_est += (te_est - self.te_est) * min(1.0, ts / 0.05)
        if not self.slip_comp or self.state not in ("RUNNING", "STOPPING"):
            self.slip_hz = 0.0
            return
        psi_r = max(psi_r, 0.2 * k["kr"] * k["psi_rated"])
        slip = d["slip_comp_gain"] / 100 * k["rr"] * self.te_est / (1.5 * k["pp"] * psi_r * psi_r) / TWO_PI
        limit = 0.1 * self.motor["rated_frequency"]
        self.slip_hz = max(-limit, min(limit, slip))

    def _vf(self, cmd, ial, ibe, ts, vmax):
        k, m, d, sig = self.k, self.motor, self.drive, self.sig
        i_mag = math.hypot(ial, ibe)
        handoff = self.state == "FS_RECOVER" and self.method == "SVC"
        if self.state == "FS_SWEEP":
            # Air-gap power = input power - stator copper loss; it changes sign at zero slip.
            self.timer += ts
            p_gap = 1.5 * (self._amp * sig["id"] - k["rs"] * i_mag * i_mag)
            self._p_gap += (p_gap - self._p_gap) * min(1.0, ts / 0.01)
            self.f_out = max(0.0, self.f_out - self._sweep_rate * ts)
            # Current-limited search: far from the rotor speed the slip is large and the impedance low, so the
            # search voltage is reduced to hold the current near FS_SEARCH_CURRENT x magnetizing current.
            # Without it the search current produces enough torque to drag a stationary rotor along.
            i_search = min(d["current_limit"], FS_SEARCH_CURRENT * k["psi_rated"] / k["lm"])
            level = d["fs_level"] / 100
            if self.i_filt > i_search:
                self.recovery *= max(0.5, 1.0 - (self.i_filt / i_search - 1.0) * ts / FS_SEARCH_TAU)
            else:
                self.recovery = min(level, self.recovery * (1.0 + ts / FS_SEARCH_TAU))
            self.recovery = max(0.005 * level, self.recovery)
            if self.timer > 0.1 and self._p_gap <= 0.0:
                self._finish_sweep(self.f_out)
            elif self.f_out <= 0.0:
                self._finish_sweep(0.0)
        elif self.state == "FS_RECOVER":
            self.recovery = min(1.0, self.recovery + ts / 0.3)
            if self.recovery >= 1.0:
                self.state = "RUNNING"
        elif not self._freq_path(cmd, ts):
            return 0.0, 0.0
        flying = self.state.startswith("FS")
        if flying:
            self.ramp = self.f_out * 120 / m["poles"]
        amplitude = min(self._vf_voltage(self.f_out, self._accel and not flying) * self.recovery, vmax)
        self._amp = amplitude
        w_e = TWO_PI * self.f_out
        angle = self.angle + 0.5 * w_e * ts
        self.angle = _wrap(self.angle + w_e * ts)
        c, s = math.cos(angle), math.sin(angle)
        i_d, i_q = ial * c + ibe * s, -ial * s + ibe * c
        if not flying:
            # Torque from air-gap power; the voltage-axis current is the active current.
            w_guard = max(abs(w_e), TWO_PI)
            te_est = k["pp"] * 1.5 * (amplitude * i_d - k["rs"] * i_mag * i_mag) / math.copysign(w_guard, w_e or 1.0)
            psi_r = k["kr"] * min(amplitude / w_guard, 1.1 * k["psi_rated"])
            self._update_slip(te_est, psi_r, ts)
        sig.update(speed_ref=self.ramp, speed_est=(self.f_out - self.slip_hz) * 120 / m["poles"], te_ref=None,
                   id_ref=None, iq_ref=None, id=i_d, iq=i_q, vd=amplitude, vq=0.0, psi_ref=None, psi_est=None,
                   pos_ref=None, angle_err=None)
        if handoff and self.state == "RUNNING":
            # V/Hz advances a voltage angle; SVC advances the flux angle.
            emf_d, emf_q = amplitude - k["rs"] * i_d, -k["rs"] * i_q
            shift = math.atan2(emf_q, emf_d) - math.copysign(math.pi / 2, w_e)
            self.angle = _wrap(self.angle + shift)
            self.svc_id = i_d * math.cos(shift) + i_q * math.sin(shift)
            self.svc_iq = -i_d * math.sin(shift) + i_q * math.cos(shift)
        return amplitude * c, amplitude * s

    def _svc(self, cmd, ial, ibe, ts, vmax):
        """Sensorless vector (frequency method): IR compensation on a stator-flux frame,
        slip compensation from torque current, optional economizer (flux reduction at light load)."""
        k, m, d, sig = self.k, self.motor, self.drive, self.sig
        if self.state == "MAGNETIZING":
            return self._svc_flux_up(ial, ibe, ts, vmax)
        if not self._freq_path(cmd, ts):
            return 0.0, 0.0
        w_e = TWO_PI * self.f_out
        angle = self.angle + 0.5 * w_e * ts
        self.angle = _wrap(self.angle + w_e * ts)
        c, s = math.cos(angle), math.sin(angle)
        i_d, i_q = ial * c + ibe * s, -ial * s + ibe * c
        a = min(1.0, ts / (d["svc_boost_filter"] / 1e3))
        self.svc_id += (i_d - self.svc_id) * a
        self.svc_iq += (i_q - self.svc_iq) * a
        psi = k["psi_rated"]
        if self.field_weakening and abs(w_e) > k["w_base"]:
            psi *= k["w_base"] / abs(w_e)
        if self.svc_economizer and self.state == "RUNNING" and not self._accel:
            # Loss-minimizing flux: aim for magnetizing current close to the torque current.
            target = max(0.5, min(1.0, abs(self.svc_iq) * k["ls"] / k["psi_rated"]))
            self.econ += (target - self.econ) * min(1.0, ts / 0.5)
        else:
            self.econ += (1.0 - self.econ) * min(1.0, ts / 0.02)
        psi *= self.econ
        vd = SVC_IR_GAIN * k["rs"] * self.svc_id
        vq = SVC_IR_GAIN * k["rs"] * self.svc_iq + w_e * psi
        mag = math.hypot(vd, vq)
        if mag > vmax:
            vd, vq = vd * vmax / mag, vq * vmax / mag
        self._update_slip(1.5 * k["pp"] * psi * i_q, k["kr"] * psi, ts)
        sig.update(speed_ref=self.ramp, speed_est=(self.f_out - self.slip_hz) * 120 / m["poles"], te_ref=None,
                   id_ref=None, iq_ref=None, id=i_d, iq=i_q, vd=vd, vq=vq, psi_ref=psi, psi_est=None,
                   pos_ref=None, angle_err=None)
        return vd * c - vq * s, vd * s + vq * c

    def _svc_flux_up(self, ial, ibe, ts, vmax):
        """DC flux-up before SVC starts: regulate magnetizing current on a fixed axis."""
        k, d, sig = self.k, self.drive, self.sig
        id_ref = min(k["psi_rated"] / k["ls"], 0.9 * d["current_limit"])
        c, s = math.cos(self.angle), math.sin(self.angle)
        i_d, i_q = ial * c + ibe * s, -ial * s + ibe * c
        wc = TWO_PI * 100
        err = id_ref - i_d
        self.int_d += k["rsig"] * wc * err * ts
        vd = max(-vmax, min(vmax, k["sig"] * wc * err + self.int_d))
        self.timer += ts
        self.svc_id, self.svc_iq = i_d, 0.0
        if self.timer >= min(1.0, 2 * k["tau_r"]):
            self.state = "RUNNING"
        sig.update(speed_ref=0.0, speed_est=0.0, te_ref=None, id_ref=id_ref, iq_ref=None, id=i_d, iq=i_q,
                   vd=vd, vq=0.0, psi_ref=k["psi_rated"], psi_est=None, pos_ref=None, angle_err=None)
        return vd * c, vd * s

    def _finish_sweep(self, f_detect):
        if f_detect < FS_MIN_FREQ * self.motor["rated_frequency"]:
            # Near 0 Hz the air-gap power is tiny and its sign is not meaningful (a rotor turning in
            # reverse also flips it here): report zero speed instead of a spurious low positive speed.
            f_detect = 0.0
        rpm = f_detect * 120 / self.motor["poles"]
        self.detected_rpm = rpm
        if abs(rpm) < self.drive["fs_threshold"]:
            self.recovery = 1.0
            self._begin_run(0.0)
        elif self.method != "FV":
            self.f_out = f_detect
            self.ramp = rpm
            self.state = "FS_RECOVER"
        else:
            self.recovery = 1.0
            self._begin_run(rpm)

    # ----- FOC -----------------------------------------------------------
    def _fs_detect(self, ts, rpm):
        self._gates_off_signals(rpm)
        self.timer += ts
        mag = math.hypot(self.ea, self.eb)
        angle = math.atan2(self.eb, self.ea)
        if self._fs_angle is not None:
            self._fs_sum += _wrap(angle - self._fs_angle)
        self._fs_angle = angle
        self._fs_mag += mag * ts
        if self.timer >= 0.04:
            w_e = self._fs_sum / self.timer if self._fs_mag / self.timer > 2.0 else 0.0
            detected = w_e / self.k["pp"] / RPM_TO_RAD
            self.detected_rpm = detected
            # Back-EMF leads the magnet axis by 90 degrees in the direction of rotation.
            self._fs_theta = _wrap(angle - math.copysign(math.pi / 2, w_e)) if w_e else None
            self._begin_run(0.0 if abs(detected) < self.drive["fs_threshold"] else detected)

    # ----- sensorless observers ---------------------------------------------
    def _observe(self, ial, ibe, ts):
        """Speed/angle estimation from commanded voltage and measured current only.

        IM: rotor-flux MRAS (voltage model = reference, current model = adaptive, PI on cross product).
        PM: active-flux observer + PLL. Both voltage-model integrators carry a low-frequency
        correction (OBS_WC), so the estimate is weak near zero speed, as in a real drive."""
        k = self.k
        if self._obs_i is None:
            self._obs_i = (ial, ibe)
        j1, j2 = self._obs_i
        self._obs_i = (ial, ibe)
        m1, m2 = 0.5 * (ial + j1), 0.5 * (ibe + j2)
        v1, v2 = self.v_app
        rs, pp = k["rs"], k["pp"]
        wo = TWO_PI * self.drive["obs_bw"]
        if self.motor_type == "IM":
            kr, sl, tau_r = k["kr"], k["sig"], k["tau_r"]
            decay = math.exp(-ts / tau_r)
            gain = k["lm"] * (1 - decay)
            q1, q2 = self.or1 * decay + gain * m1, self.or2 * decay + gain * m2
            a = pp * self.w_est_raw * ts
            c, s = math.cos(a), math.sin(a)
            self.or1, self.or2 = q1 * c - q2 * s, q1 * s + q2 * c
            ms1, ms2 = sl * ial + kr * self.or1, sl * ibe + kr * self.or2
            self.os1 += (v1 - rs * m1 + OBS_WC * (ms1 - self.os1)) * ts
            self.os2 += (v2 - rs * m2 + OBS_WC * (ms2 - self.os2)) * ts
            rv1, rv2 = (self.os1 - sl * ial) / kr, (self.os2 - sl * ibe) / kr
            norm = max(math.hypot(self.or1, self.or2) * math.hypot(rv1, rv2), (0.1 * kr * k["psi_rated"]) ** 2)
            err = (self.or1 * rv2 - self.or2 * rv1) / norm
            self.obs_int += wo * wo * err * ts
            self.w_est_raw = (2 * wo * err + self.obs_int) / pp
        else:
            ld, lq, flux = k["ld"], k["lq"], k["flux"]
            th = self.th_est
            c, s = math.cos(th), math.sin(th)
            idh, iqh = m1 * c + m2 * s, -m1 * s + m2 * c
            md, mq = ld * idh + flux, lq * iqh
            ms1, ms2 = md * c - mq * s, md * s + mq * c
            self.os1 += (v1 - rs * m1 + OBS_WC * (ms1 - self.os1)) * ts
            self.os2 += (v2 - rs * m2 + OBS_WC * (ms2 - self.os2)) * ts
            err = _wrap(math.atan2(self.os2 - lq * ibe, self.os1 - lq * ial) - th)
            self.obs_int += wo * wo * err * ts
            w_e = 2 * wo * err + self.obs_int
            self.th_est = _wrap(th + w_e * ts)
            self.w_est_raw = w_e / pp
        self.w_est += (self.w_est_raw - self.w_est) * min(1.0, ts * wo / 2)

    def _dtc(self, cmd, rpm, ia, ib, ts):
        """Sampled switching-table DTC, with an encoder-assisted current-model flux estimate."""
        k, d = self.k, self.drive
        we = k["pp"] * self.w
        if self.motor_type == "IM":
            decay = math.exp(-ts / k["tau_r"])
            a = decay * self.or1 + (1 - decay) * k["lm"] * ia
            b = decay * self.or2 + (1 - decay) * k["lm"] * ib
            c, s = math.cos(we * ts), math.sin(we * ts)
            self.or1, self.or2 = a * c - b * s, a * s + b * c
            fa = k["kr"] * self.or1 + k["sig"] * ia
            fb = k["kr"] * self.or2 + k["sig"] * ib
            target = min(k["psi_rated"], k["ls"] * 0.9 * d["current_limit"])
        else:
            c, s = math.cos(self.theta), math.sin(self.theta)
            fd = k["flux"] + k["ld"] * (ia * c + ib * s)
            fq = k["lq"] * (ib * c - ia * s)
            fa, fb = fd * c - fq * s, fd * s + fq * c
            target = k["flux"]
        if self.field_weakening and abs(we) > 1:
            target = min(target, self.vdc / (SQRT3 * abs(we)))
        flux = math.hypot(fa, fb)
        angle = math.atan2(fb, fa)
        torque = 1.5 * k["pp"] * (fa * ib - fb * ia)
        limit = 1.5 * k["pp"] * target * d["current_limit"]
        ref = self._torque_command(cmd, rpm, limit, ts)
        if ref is None:
            return
        if abs(target - flux) > 0.015 * target:
            self.dtc_flux_up = flux < target
        sector = round(angle / (math.pi / 3))
        error = ref - torque
        if math.hypot(ia, ib) > d["current_limit"]:
            index = round(math.atan2(ib, ia) / (math.pi / 3)) + 3
        elif flux < 0.8 * target:
            index = sector
        elif abs(error) > 0.025 * limit:
            step = 1 if self.dtc_flux_up else 2
            index = sector + (step if error > 0 else -step)
        else:
            index = sector if flux < 0.985 * target else None
        self.duty = (0, 0, 0) if index is None else DTC_VECTORS[index % 6]
        a, b, c = self.duty
        va, vb = self.vdc * (2 * a - b - c) / 3, self.vdc * (b - c) / SQRT3
        self.v_app = va, vb
        c, s = math.cos(angle), math.sin(angle)
        self.sig.update(te_ref=ref, speed_est=rpm, id=c * ia + s * ib, iq=c * ib - s * ia,
                        vd=c * va + s * vb, vq=c * vb - s * va, vab_avg=self.vdc * (a - b),
                        psi_ref=target, psi_est=flux)

    # ----- Flux Vector ---------------------------------------------------------
    def _foc(self, cmd, rpm, ial, ibe, ts, vmax):
        k, d, sig = self.k, self.drive, self.sig
        pp = k["pp"]
        imax = d["current_limit"]
        wc = TWO_PI * d["current_bw"]
        im = self.motor_type == "IM"
        sensorless = self.sensorless
        fb_rpm = self.w_est / RPM_TO_RAD if sensorless else rpm
        w_fb = fb_rpm * RPM_TO_RAD
        if not im and self.if_phase == "IPD":
            return self._six_pole(ial, ibe, ts, vmax)
        if im:
            w_r = pp * w_fb
            psi_ref = k["psi_rated"]
            if self.field_weakening and abs(w_r) > k["w_base"]:
                psi_ref *= k["w_base"] / abs(w_r)
            id_ref = min(psi_ref / k["lm"], 0.9 * imax)
            self.psi_est += (k["lm"] * sig["id"] - self.psi_est) * ts / k["tau_r"]
            psi_g = max(self.psi_est, 0.05 * k["psi_rated"])
            kt = 1.5 * pp * k["kr"] * psi_g
        else:
            id_ref = self.id_fw if self.field_weakening else 0.0
            kt = 1.5 * pp * k["flux"]
            if sensorless and self.if_enable and self.state in ("RUNNING", "STOPPING"):
                self._if_supervise(fb_rpm, ial, ibe, kt)
        if_active = not im and self.if_phase != "CLOSED"
        iq_max = math.sqrt(max(0.0, imax * imax - id_ref * id_ref))

        te_ref = None
        if self.state == "MAGNETIZING":
            self.timer += ts
            te_ref = 0.0
            if self.timer >= min(1.0, 2 * k["tau_r"]):
                self.state = "RUNNING"
            sig["speed_ref"], sig["pos_ref"] = 0.0, None
        elif if_active:
            result = self._if_start(cmd, ts)
            if result is None:
                return 0.0, 0.0
            id_ref, w_e = result
            iq_ref = 0.0
        else:
            te_ref = self._torque_command(cmd, fb_rpm, kt * iq_max, ts)
            if te_ref is None:
                return 0.0, 0.0
        if te_ref is not None:
            iq_ref = max(-iq_max, min(iq_max, te_ref / kt))

        if im:
            w_sl = k["lm"] * iq_ref / (k["tau_r"] * psi_g)
            # Orientation uses the unfiltered estimate; a filter lag here would corrupt the small slip angle.
            w_e = pp * (self.w_est_raw if sensorless else self.w) + w_sl
            self.angle = _wrap(self.angle + w_e * ts)
            theta = self.angle
            ld = lq = k["sig"]
            r = k["rsig"]
            angle_err = _wrap(theta - math.atan2(self.p2, self.p1))
        else:
            if if_active:
                theta = self.if_angle
            elif sensorless:
                theta, w_e = self.th_est, pp * w_fb
            else:
                theta, w_e = self.theta, pp * self.w
            ld, lq, r = k["ld"], k["lq"], k["rs"]
            angle_err = _wrap(theta - self.theta)
        c, s = math.cos(theta), math.sin(theta)
        i_d, i_q = ial * c + ibe * s, -ial * s + ibe * c
        e_d, e_q = id_ref - i_d, iq_ref - i_q
        emf = k["kr"] * self.psi_est if im else (0.0 if if_active else k["flux"])
        vd = ld * wc * e_d + self.int_d - w_e * lq * i_q
        vq = lq * wc * e_q + self.int_q + w_e * (ld * i_d + emf)
        mag = math.hypot(vd, vq)
        limit = 0.98 * vmax
        if mag > limit:
            vd, vq = vd * limit / mag, vq * limit / mag
        else:
            self.int_d += r * wc * e_d * ts
            self.int_q += r * wc * e_q * ts
        if not im and self.field_weakening and not if_active:
            self.id_fw = max(-0.9 * imax, min(0.0, self.id_fw + 50.0 * (0.92 * vmax - mag) * ts))
        psi = (psi_ref, self.psi_est) if im else (None, None)
        sig.update(speed_est=fb_rpm if sensorless else rpm, te_ref=te_ref, id_ref=id_ref, iq_ref=iq_ref,
                   id=i_d, iq=i_q, vd=vd, vq=vq, psi_ref=psi[0], psi_est=psi[1],
                   angle_err=math.degrees(angle_err))
        out = theta + 0.5 * w_e * ts
        c, s = math.cos(out), math.sin(out)
        return vd * c - vq * s, vd * s + vq * c

    def _torque_command(self, cmd, fb_rpm, te_max, ts):
        """Outer loops per control mode. Returns the torque reference, or None when stopped."""
        d, sig = self.drive, self.sig
        stopping = self.state == "STOPPING"
        mode = "VELOCITY" if stopping or self.state == "EM_ENGAGING" else self.mode
        pos_ref = None
        if mode == "POSITION":
            ref = self._position_profile(ts)
            pos_ref = self.pos_ref
        elif mode == "TORQUE":
            # SLAT: the speed regulator acts as a speed limit in the direction of the torque reference.
            self.ramp = math.copysign(cmd, d["torque_ref"]) if d["torque_ref"] else cmd
            self.bus_limited = False
            ref = self.ramp
        else:
            self._ramp_regulated(cmd, ts)
            ref = self.ramp
        error = (ref - fb_rpm) * RPM_TO_RAD
        raw = d["speed_kp"] * error + self.speed_int
        te_spd = max(-te_max, min(te_max, raw))
        te = te_spd
        if mode == "TORQUE":
            t_ref = max(-te_max, min(te_max, d["torque_ref"]))
            te = min(t_ref, te_spd) if t_ref >= 0 else max(t_ref, te_spd)
        if self.vdc > self._bus_level() and te * fb_rpm < 0:
            te = 0.0
        if mode == "TORQUE" and te != te_spd:
            # Torque reference selected: track the integrator so the speed limit engages bumplessly.
            self.speed_int = max(-te_max, min(te_max, te - d["speed_kp"] * error))
        elif abs(raw) < te_max or raw * error < 0:
            self.speed_int += d["speed_ki"] * error * ts
        sig["speed_ref"], sig["pos_ref"] = ref, pos_ref
        if stopping and self.ramp == 0.0 and (self.last_stop_mode == "RAMP_EM_BRAKE"
                                               or abs(fb_rpm) < max(d["fs_threshold"], 1.0)):
            self._finish_ramp_stop()
            return None
        return te

    def _position_profile(self, ts):
        """Point-to-point trapezoidal profile plus a P position loop; returns the speed reference (rpm)."""
        d = self.drive
        acc = self.k["rated_rpm"] / d["accel"]
        dec = self.k["rated_rpm"] / d["decel"]
        remaining = d["position_cmd"] - self.pos_ref
        v = self.prof_v
        v_stop = 60 * math.sqrt(2 * dec / 60 * abs(remaining))
        target = math.copysign(min(d["speed_cmd"], v_stop), remaining)
        rising = abs(target) > abs(v) and target * v >= 0
        step = (acc if rising else dec) * ts
        v += max(-step, min(step, target - v))
        if abs(remaining) <= abs(v) / 60 * ts or (abs(remaining) < 1e-6 and abs(v) < 2 * dec * ts):
            self.pos_ref, v = d["position_cmd"], 0.0
        else:
            self.pos_ref += v / 60 * ts
        self.prof_v = self.ramp = v
        return v + d["pos_kp"] * (self.pos_ref - self.pos) * 60

    # ----- PM I/f start -------------------------------------------------------------
    def _six_pole(self, ial, ibe, ts, vmax):
        """Static Six Pole detection: equal-width voltage pulses in six directions. Magnet saturation lowers Ld
        along the north pole, so that pulse reaches a higher current; the first harmonic of the six peaks gives
        the rotor angle without moving the rotor."""
        sig, p = self.sig, self._ipd
        sig.update(speed_ref=0.0, speed_est=0.0, te_ref=None, id_ref=None, iq_ref=None, pos_ref=None, angle_err=None)
        if self.state == "STOPPING":
            self._finish_ramp_stop()
            return 0.0, 0.0
        target = self.drive["ipd_current"] / 100 * self.drive["current_limit"]
        v_pulse = min(0.9 * vmax, self.k["ld"] * target / (IPD_PULSE_PERIODS * ts))
        p["n"] += 1
        ang = IPD_ANGLES[p["k"]]
        proj = ial * math.cos(ang) + ibe * math.sin(ang)
        mag = 0.0
        if p["stage"] == "PULSE":
            if p["n"] <= IPD_PULSE_PERIODS:
                mag = v_pulse
            else:
                p["peaks"].append(proj)
                p["stage"], p["n"] = "RETURN", 1
        if p["stage"] == "RETURN":
            # Ld != Lq leaves current off the pulse axis, so oppose the whole current vector until it is ~0.
            i_mag = math.hypot(ial, ibe)
            if i_mag > 0.03 * target and p["n"] <= 3 * IPD_PULSE_PERIODS:
                v_ret = min(v_pulse, i_mag / target * v_pulse * 1.5)
                sig.update(vd=-v_ret, vq=0.0, id=proj, iq=0.0)
                return -v_ret * ial / i_mag, -v_ret * ibe / i_mag
            p["stage"], p["n"] = "REST", 1
        if p["stage"] == "REST" and p["n"] > IPD_REST_PERIODS:
            p["k"] += 1
            if p["k"] == len(IPD_ANGLES):
                return self._six_pole_finish()
            p["stage"], p["n"] = "PULSE", 1
            ang = IPD_ANGLES[p["k"]]
            mag = v_pulse
        sig.update(vd=mag, vq=0.0, id=proj, iq=0.0)
        return mag * math.cos(ang), mag * math.sin(ang)

    def _six_pole_finish(self):
        peaks = self._ipd["peaks"]
        est = math.atan2(sum(v * math.sin(a) for v, a in zip(peaks, IPD_ANGLES)),
                         sum(v * math.cos(a) for v, a in zip(peaks, IPD_ANGLES)))
        self.ipd_result = {"estimate": math.degrees(est) % 360, "actual": math.degrees(self.theta) % 360,
                           "peaks": tuple(peaks)}
        self.if_phase, self.if_angle, self.timer = "IF", est, 0.0
        self.int_d = self.int_q = 0.0
        self._reset_observer(0.0, est)
        return 0.0, 0.0

    def _if_supervise(self, fb_rpm, ial, ibe, kt):
        d, k = self.drive, self.k
        trans = d["if_transition"] / 100 * k["rated_rpm"]
        back = max(0.0, trans - d["if_hysteresis"] / 100 * k["rated_rpm"])
        if self.if_phase == "IF" and abs(self.ramp) >= trans:
            # Hand over to the observer with the present torque so the speed loop starts bumplessly.
            th = self.th_est
            self.speed_int = kt * (-ial * math.sin(th) + ibe * math.cos(th))
            self.int_d = self.int_q = 0.0
            self.if_phase = "CLOSED"
        elif self.if_phase == "CLOSED" and abs(fb_rpm) < back and abs(self.ramp) < back:
            self.if_angle, self.ramp = self.th_est, fb_rpm
            self.int_d = self.int_q = 0.0
            self.if_phase = "IF"

    def _if_start(self, cmd, ts):
        """Open-loop current vector: align the rotor, then rotate at the ramp frequency."""
        d, k, sig = self.drive, self.k, self.sig
        current = d["if_current"] / 100 * d["current_limit"]
        if self.if_phase == "ALIGN":
            self.timer += ts
            ramp = d["if_ramp_period"]
            if ramp > 0:
                current *= min(1.0, self.timer / ramp)
            if self.timer >= ramp + d["if_align_hold"]:
                self.if_phase = "IF"
                self._reset_observer(0.0, self.if_angle)
            sig["speed_ref"], sig["pos_ref"] = 0.0, None
            return current, 0.0
        per_s = k["rated_rpm"]
        self._ramp(cmd, per_s / d["accel"], per_s / d["decel"], ts)
        if self.state == "STOPPING" and self.ramp == 0.0:
            self._finish_ramp_stop()
            return None
        w_e = k["pp"] * self.ramp * RPM_TO_RAD
        self.if_angle = _wrap(self.if_angle + w_e * ts)
        sig["speed_ref"], sig["pos_ref"] = self.ramp, None
        return current, w_e

    # ----- plants (inner loops are hand-inlined for speed) ----------------
    def _env(self):
        d = self.drive
        load = d["load"] + (JAM_TORQUE if self.faults["load_jam"] else 0.0)
        sag = 1.0 - d["sag_depth"] / 100 if self.faults["line_sag"] else 1.0
        line = (math.sqrt(2) * d["line_voltage"] * sag, TWO_PI * d["line_freq"], 2 * d["line_l"] * 1e-3,
                self.faults["input_phase_loss"], math.sqrt(2) * d["line_voltage"])
        return (load, d["friction"], d["inertia"], d["dc_cap"] * 1e-6,
                line, not self.faults["power_loss"], self.k["brake_on"], d["brake_r"])

    def _mech(self, w, te, load, friction, inertia, dt):
        if w > 1e-9:
            net = te - load - friction * w
        elif w < -1e-9:
            net = te + load - friction * w
        elif abs(te) <= load:
            return 0.0
        else:
            net = te - math.copysign(load, te)
        new = w + net / inertia * dt
        if w * new < 0 and abs(te) <= load:
            return 0.0
        return new

    def _plant_im(self):
        k = self.k
        copper_factor = max(0.1, 1 + COPPER_TEMP_COEFF * (self.motor_temp - 25.0))
        dt, pp, lm, kr, tau_r, sig_ls, rs = (k["dt"], k["pp"], k["lm"], k["kr"],
                                             k["tau_r"] / copper_factor, k["sig"], k["rs"] * copper_factor)
        inv_tau, lm_tau, inv_sig = 1 / tau_r, lm / tau_r, 1 / sig_ls
        load, friction, inertia, cap, vsrc, powered, brake_on, brake_r = self._env()
        open_a = self.faults["phase_a_open"]
        gates = self.gates
        da, db, dc = self.duty
        i1, i2, p1, p2, w, vdc = self.i1, self.i2, self.p1, self.p2, self.w, self.vdc
        open_circuit = self.open_circuit and not gates
        brake = self.brake_on
        mech = self._mech
        inv_w = SUBSTEPS / 2
        decay = math.exp(-dt * inv_tau)
        gain = lm * (1 - decay)
        cos, sin = math.cos, math.sin
        off_vab_sum = 0.0

        def rot(p1, p2, i1, i2, wr):
            # Exact decay and rotation avoid the energy gain of explicit Euler.
            q1, q2 = p1 * decay + gain * i1, p2 * decay + gain * i2
            c, s = cos(wr * dt), sin(wr * dt)
            return q1 * c - q2 * s, q1 * s + q2 * c

        for substep, (lo, _width) in enumerate(self.carrier):
            wr = pp * w
            ia = i1
            ib = -0.5 * i1 + HALF_SQRT3 * i2
            ic = -0.5 * i1 - HALF_SQRT3 * i2
            dpa = lm_tau * i1 - inv_tau * p1 - wr * p2
            dpb = lm_tau * i2 - inv_tau * p2 + wr * p1
            ea, eb = kr * dpa, kr * dpb
            if gates:
                sa = min(1.0, max(0.0, (da - lo) * inv_w))
                sb = min(1.0, max(0.0, (db - lo) * inv_w))
                sc = min(1.0, max(0.0, (dc - lo) * inv_w))
            elif not open_circuit:
                sa, sb, sc = ia <= 0, ib <= 0, ic <= 0
            if open_circuit:
                idc = 0.0
                p1, p2 = rot(p1, p2, i1, i2, wr)
                va, vb = ea, eb
                vab = ea - (-0.5 * ea + HALF_SQRT3 * eb)
                pole_voltages = (None, None, None)
            else:
                va = vdc * (2 * sa - sb - sc) / 3
                vb = vdc * (sb - sc) / SQRT3
                vab = vdc * (sa - sb)
                pole_voltages = (vdc * sa, vdc * sb, vdc * sc)
                n1 = i1 + (va - rs * i1 - ea) * inv_sig * dt
                n2 = i2 + (vb - rs * i2 - eb) * inv_sig * dt
                p1, p2 = rot(p1, p2, i1, i2, wr)
                if open_a:
                    n1 = 0.0
                if not gates:
                    nb = -0.5 * n1 + HALF_SQRT3 * n2
                    nc = -0.5 * n1 - HALF_SQRT3 * n2
                    if (ia * n1 < 0) or ib * nb < 0 or ic * nc < 0 or (abs(n1) + abs(n2) < 1e-6):
                        n1 = n2 = 0.0
                        open_circuit = True
                # Mean of old/new current keeps the bus energy balance exact.
                idc = 0.75 * (va * (i1 + n1) + vb * (i2 + n2)) / vdc if vdc > 1.0 else 0.0
                i1, i2 = n1, n2
            if not gates:
                off_vab_sum += vab
                self.sig["vab_avg"] = off_vab_sum / (substep + 1)
            te = 1.5 * pp * kr * (p1 * i2 - p2 * i1)
            if self.state == "DC_BRAKE":
                self.brake_energy += max(0.0, -te * w) * dt / 3.6e6
            em_torque = self.drive["em_brake_torque"] if self.em_brake_applied else 0.0
            previous_w = w
            w = mech(w, te, load + em_torque, friction, inertia, dt)
            energy = em_torque * abs(previous_w + w) * 0.5 * dt / 3.6e6
            self.em_brake_energy += energy
            self.brake_energy += energy
            if self.state == "EM_BRAKE" and w == 0.0:
                self.state = "STOPPED"
            vdc, brake = self._bus(vdc, idc, brake, cap, vsrc, powered, brake_on, brake_r, dt)
            self._maybe_record(ia, ib, ic, w, te, load, vdc, vab, ea, eb, idc, p1, p2, va, vb)
        self.i1, self.i2, self.p1, self.p2, self.w, self.vdc = i1, i2, p1, p2, w, vdc
        self.open_circuit, self.brake_on, self.te, self.ea, self.eb = open_circuit, brake, te, ea, eb

    def _pmsm_diode_step(self, i_d, i_q, theta, w, vdc, open_a, rs, flux):
        """One passive-bridge step, including floating phases and diode turn-on."""
        k = self.k
        dt, pp, ld, lq = k["dt"], k["pp"], k["ld"], k["lq"]
        co, si = math.cos(theta), math.sin(theta)
        we = pp * w
        ial, ibe = i_d * co - i_q * si, i_d * si + i_q * co
        old = (ial, -0.5 * ial + HALF_SQRT3 * ibe, -0.5 * ial - HALF_SQRT3 * ibe)
        ea, eb = -we * flux * si, we * flux * co
        emf = (ea, -0.5 * ea + HALF_SQRT3 * eb, -0.5 * ea - HALF_SQRT3 * eb)
        available = (1, 2) if open_a else (0, 1, 2)
        if abs(i_d) + abs(i_q) < 1e-9 and max(emf[p] for p in available) - min(emf[p] for p in available) <= vdc:
            return 0.0, 0.0, ea, eb, emf[0] - emf[1], 0.0, True

        co_next, si_next = math.cos(theta + we * dt), math.sin(theta + we * dt)
        ld_inc = ld * (1.0 - min(0.5, max(-0.5, PM_SAT * ld / flux * i_d))) if flux > 0 else ld

        def step(poles):
            va = vdc * (2 * poles[0] - poles[1] - poles[2]) / 3
            vb = vdc * (poles[1] - poles[2]) / SQRT3
            vd, vq = va * co + vb * si, -va * si + vb * co
            nd = i_d + (vd - rs * i_d + we * lq * i_q) / ld_inc * dt
            nq = i_q + (vq - rs * i_q - we * (ld * nd + flux)) / lq * dt
            alpha, beta = nd * co_next - nq * si_next, nd * si_next + nq * co_next
            phases = (alpha, -0.5 * alpha + HALF_SQRT3 * beta, -0.5 * alpha - HALF_SQRT3 * beta)
            return nd, nq, va, vb, phases

        candidates = []
        for high in available:
            for low in available:
                if high == low:
                    continue
                floating = next(p for p in range(3) if p != high and p != low)
                poles = [0.0, 0.0, 0.0]
                poles[high] = 1.0
                a = step(poles)
                poles[floating] = 1.0
                b = step(poles)
                delta = b[4][floating] - a[4][floating]
                if abs(delta) < 1e-15:
                    continue
                floating_pole = -a[4][floating] / delta
                if floating != 0 or not open_a:
                    if not -1e-9 <= floating_pole <= 1.0 + 1e-9:
                        continue
                poles[floating] = floating_pole
                result = step(poles)
                if result[4][high] <= 1e-8 and result[4][low] >= -1e-8:
                    candidates.append((poles, result))
        if not open_a:
            for mask in range(1, 7):
                poles = [(mask >> p) & 1 for p in range(3)]
                result = step(poles)
                if all((result[4][p] <= 1e-8 if poles[p] else result[4][p] >= -1e-8)
                       for p in range(3)):
                    candidates.append((poles, result))
        if candidates:
            poles, (nd, nq, va, vb, phases) = candidates[0]
            vab = vdc * (poles[0] - poles[1])
            if vdc > 1e-9:
                idc = 0.75 * (va * (ial + phases[0]) +
                              vb * (ibe + (phases[1] - phases[2]) / SQRT3)) / vdc
            else:
                idc = sum(min(0.0, (old[p] + phases[p]) / 2) for p in available)
            return nd, nq, va, vb, vab, idc, False
        return 0.0, 0.0, ea, eb, emf[0] - emf[1], 0.0, True

    def _plant_pmsm(self):
        k = self.k
        copper_factor = max(0.1, 1 + COPPER_TEMP_COEFF * (self.motor_temp - 25.0))
        flux_factor = max(0.1, 1 + self.drive["pm_flux_temp_coeff"] / 100 * (self.motor_temp - 25.0))
        dt, pp, rs, ld, lq, flux = (k["dt"], k["pp"], k["rs"] * copper_factor,
                                    k["ld"], k["lq"], k["flux"] * flux_factor)
        load, friction, inertia, cap, vsrc, powered, brake_on, brake_r = self._env()
        open_a = self.faults["phase_a_open"]
        gates = self.gates
        da, db, dc = self.duty
        i_d, i_q, theta, w, vdc = self.i1, self.i2, self.theta, self.w, self.vdc
        open_circuit = self.open_circuit and not gates
        brake = self.brake_on
        mech = self._mech
        cos, sin = math.cos, math.sin
        inv_w = SUBSTEPS / 2
        sat = PM_SAT * ld / flux if flux > 0 else 0.0
        off_vab_sum = 0.0
        for substep, (lo, _width) in enumerate(self.carrier):
            co, si = cos(theta), sin(theta)
            we = pp * w
            ial = i_d * co - i_q * si
            ibe = i_d * si + i_q * co
            ia = ial
            ib = -0.5 * ial + HALF_SQRT3 * ibe
            ic = -0.5 * ial - HALF_SQRT3 * ibe
            ea, eb = -we * flux * si, we * flux * co
            if gates:
                sa = min(1.0, max(0.0, (da - lo) * inv_w))
                sb = min(1.0, max(0.0, (db - lo) * inv_w))
                sc = min(1.0, max(0.0, (dc - lo) * inv_w))
                va = vdc * (2 * sa - sb - sc) / 3
                vb = vdc * (sb - sc) / SQRT3
                vab = vdc * (sa - sb)
                vd = va * co + vb * si
                vq = -va * si + vb * co
                # Incremental Ld falls when d-axis current adds to the magnet flux (saturation), rises when it opposes.
                ld_inc = ld * (1.0 - min(0.5, max(-0.5, sat * i_d)))
                n_d = i_d + (vd - rs * i_d + we * lq * i_q) / ld_inc * dt
                n_q = i_q + (vq - rs * i_q - we * (ld * n_d + flux)) / lq * dt
                if open_a:
                    nbe = n_d * si + n_q * co
                    n_d, n_q = nbe * si, nbe * co
                idc = 0.75 * (vd * (i_d + n_d) + vq * (i_q + n_q)) / vdc if vdc > 1.0 else 0.0
                i_d, i_q = n_d, n_q
            else:
                i_d, i_q, va, vb, vab, idc, open_circuit = self._pmsm_diode_step(
                    i_d, i_q, theta, w, vdc, open_a, rs, flux)
            if not gates:
                off_vab_sum += vab
                self.sig["vab_avg"] = off_vab_sum / (substep + 1)
            te = 1.5 * pp * (flux * i_q + (ld - lq) * i_d * i_q)
            if self.state == "DC_BRAKE":
                self.brake_energy += max(0.0, -te * w) * dt / 3.6e6
            em_torque = self.drive["em_brake_torque"] if self.em_brake_applied else 0.0
            previous_w = w
            w = mech(w, te, load + em_torque, friction, inertia, dt)
            energy = em_torque * abs(previous_w + w) * 0.5 * dt / 3.6e6
            self.em_brake_energy += energy
            self.brake_energy += energy
            if self.state == "EM_BRAKE" and w == 0.0:
                self.state = "STOPPED"
            theta += pp * w * dt
            if theta > math.pi:
                theta -= TWO_PI
            elif theta < -math.pi:
                theta += TWO_PI
            if open_a and not open_circuit:
                # The open phase is fixed in the stator frame, not the rotating dq frame.
                beta = i_d * si + i_q * co
                i_d, i_q = beta * sin(theta), beta * cos(theta)
            vdc, brake = self._bus(vdc, idc, brake, cap, vsrc, powered, brake_on, brake_r, dt)

            self._maybe_record(ia, ib, ic, w, te, load, vdc, vab, ea, eb, idc,
                               ld * i_d + flux, lq * i_q, va, vb)
        self.i1, self.i2, self.theta, self.w, self.vdc = i_d, i_q, theta, w, vdc
        self.open_circuit, self.brake_on, self.te, self.ea, self.eb = open_circuit, brake, te, ea, eb

    def _bus(self, vdc, idc, brake, cap, line, powered, brake_on, brake_r, dt):
        """Three-phase line -> 6-pulse diode bridge -> (precharge) -> DC capacitor. Two line inductors carry
        the rectifier current at any instant; the diodes block reverse current, so regeneration cannot return."""
        vpk, w_line, l_eq, phase_lost, v_nominal = line
        self.v_line_pk += ((vpk if powered else 0.0) - self.v_line_pk) * min(1.0, dt / LINE_ENVELOPE_TAU)
        vpk = self.v_line_pk
        th = self.line_angle + w_line * dt
        if th > math.pi:
            th -= TWO_PI
        self.line_angle = th
        i_src = 0.0
        if powered:
            c, s = math.cos(th) * vpk / SQRT3, math.sin(th) * vpk / SQRT3
            v = (c, -0.5 * c + HALF_SQRT3 * s, -0.5 * c - HALF_SQRT3 * s)
            phases = (0, 1) if phase_lost else (0, 1, 2)
            hi = max(phases, key=v.__getitem__)
            lo = min(phases, key=v.__getitem__)
            v_rect = v[hi] - v[lo]
            if vdc < PRECHARGE_ON * v_nominal:
                self.precharge = True
            elif vdc > PRECHARGE_OFF * v_nominal:
                self.precharge = False
            r = 2 * LINE_RESISTANCE + (PRECHARGE_RESISTANCE if self.precharge else 0.0)
            i_src = (self.i_line + (v_rect - vdc) / l_eq * dt) / (1.0 + r * dt / l_eq)
            if i_src <= 0.0:
                i_src = 0.0
            self.line_pair = (hi, lo) if i_src > 0.0 else None
            self.v_rect = v_rect
        else:
            self.precharge = True   # power-loss detection opens the precharge bypass
            self.line_pair = None
            self.v_rect = 0.0
        self.i_line = i_src
        if self.brake_enabled and vdc > brake_on:
            brake = True
        elif vdc < brake_on - 20 * self.drive["line_voltage"] / 480 or not self.brake_enabled:
            brake = False
        if brake:
            self.brake_energy += vdc * vdc / brake_r * dt / 3.6e6
        i_out = idc + vdc / BLEED_RESISTANCE + (vdc / brake_r if brake else 0.0)
        return max(0.0, vdc + (i_src - i_out) / cap * dt), brake

    def _maybe_record(self, ia, ib, ic, w, te, load, vdc, vab, ea, eb, idc, f1, f2, va, vb):
        phase_rms = math.sqrt((ia * ia + ib * ib + ic * ic) / 3)
        self.thermal_load = phase_rms * math.sqrt(2) / self.drive["current_limit"]
        dt = self.k["dt"]
        a = min(1.0, dt / 0.1)
        i_beta = (ib - ic) / SQRT3
        self._mean_i_sq += a * (phase_rms ** 2 - self._mean_i_sq)
        self._mean_v_sq += a * ((va * va + vb * vb) / 2 - self._mean_v_sq)
        self._mean_electric_power += a * (1.5 * (va * ia + vb * i_beta) - self._mean_electric_power)
        self._mean_mech_power += a * (te * w - self._mean_mech_power)
        self._measurement_time += dt
        d, k = self.drive, self.k
        copper_factor = max(0.1, 1 + COPPER_TEMP_COEFF * (self.motor_temp - 25.0))
        motor_loss = 3 * k["rs"] * copper_factor * phase_rms ** 2
        if self.motor_type == "IM":
            lr = k["lm"] / k["kr"]
            rotor_alpha = (f1 - k["lm"] * ia) / lr
            rotor_beta = (f2 - k["lm"] * i_beta) / lr
            motor_loss += 1.5 * k["rr"] * copper_factor * (rotor_alpha ** 2 + rotor_beta ** 2)
        current_sum = abs(ia) + abs(ib) + abs(ic)
        device_loss = DEVICE_DROP * current_sum
        if self.gates:
            device_loss += 0.5 * vdc * current_sum * SWITCHING_TIME / k["ts"]
        self.motor_temp += (d["ambient_temp"] + d["motor_thermal_r"] * motor_loss - self.motor_temp) * dt / d["motor_thermal_tau"]
        self.igbt_temp += (d["ambient_temp"] + d["igbt_thermal_r"] * device_loss - self.igbt_temp) * dt / d["igbt_thermal_tau"]
        self._rec_count += 1
        if self._rec_count * self.k["dt"] < self.record_interval:
            return
        self._rec_count = 0
        s = self.sig
        moving_load = load if abs(w) > 1e-9 else min(load, abs(te))
        slip_rpm = None
        if self.motor_type == "IM":
            flux_sq = f1 * f1 + f2 * f2
            if flux_sq > (0.001 * self.k["psi_rated"]) ** 2:
                ibeta = (ib - ic) / SQRT3
                relative_electrical = self.k["lm"] / self.k["tau_r"] * (f1 * ibeta - f2 * ia) / flux_sq
                slip_rpm = relative_electrical / self.k["pp"] / RPM_TO_RAD
        if self.method == "DTC":
            if self.motor_type == "IM":
                f1 = self.k["kr"] * f1 + self.k["sig"] * ia
                f2 = self.k["kr"] * f2 + self.k["sig"] * (ib - ic) / SQRT3
            flux = (s["psi_ref"], s["psi_est"], math.hypot(f1, f2))
        elif self.motor_type == "IM":
            flux = (s.get("psi_ref"), s.get("psi_est"), math.hypot(f1, f2))
        else:
            flux = (f1, f2, math.hypot(f1, f2))
        p_dc = vdc * idc / 1e3
        p_mech = te * w / 1e3
        apparent = 3.0 * math.sqrt(self._mean_v_sq * self._mean_i_sq)
        power_factor = (max(-100.0, min(100.0, 100.0 * self._mean_electric_power / apparent))
                        if self._measurement_time >= 0.1 and apparent > 10 else None)
        efficiency = (max(0.0, min(100.0, 100.0 * self._mean_mech_power / self._mean_electric_power))
                      if self._measurement_time >= 0.1 and self._mean_electric_power > 10
                      and self._mean_mech_power > 0 else None)
        if self.motor_type == "IM":
            torque_limit = 1.5 * self.k["pp"] * self.k["psi_rated"] * self.drive["current_limit"]
        else:
            torque_limit = 1.5 * self.k["pp"] * self.k["flux"] * self.drive["current_limit"]
        dc_brake_power = max(0.0, -te * w) / 1000.0 if self.state == "DC_BRAKE" else 0.0
        em_brake_power = abs(w) * self.drive["em_brake_torque"] / 1000.0 if self.em_brake_applied else 0.0
        brake_resistor_power = vdc * vdc / self.drive["brake_r"] / 1e3 if self.brake_on else 0.0
        brake_power = brake_resistor_power + dc_brake_power + em_brake_power
        current_thd_est = voltage_thd_est = None
        self.records.append((
            self.t, ia, ib, ic, w / RPM_TO_RAD, s["speed_ref"], s["speed_est"], te, s["te_ref"],
            math.copysign(moving_load, w) + self.drive["friction"] * w if w else moving_load,
            s["id_ref"], s["id"], s["iq_ref"], s["iq"], s["vd"], s["vq"], s["vmax"], vdc, vab, s["vab_avg"],
            ea, eb, flux[0], flux[1], flux[2], p_dc, p_mech, 1.0 if self.brake_on else 0.0,
            self.pos, s["pos_ref"], s["angle_err"] if self.gates else None,
            START_PHASE_CODE.get(self.if_phase, 0.0) if self.gates else 0.0,
            *self.line_currents(), self.v_rect, self._measured_a(ia),
            efficiency, power_factor, slip_rpm, torque_limit, self.igbt_temp, self.motor_temp,
            brake_power, self.brake_energy, current_thd_est, voltage_thd_est, self.thermal_load * 100.0,
            em_brake_power * 1000.0, self.em_brake_energy * 3.6e6, 1.0 if self.em_brake_applied else 0.0,
        ))
        snap = self.trip_snapshot
        if snap is not None and self.t <= snap["t"] + 0.02:
            snap["rows"].append(self.records[-1])

    def line_currents(self):
        i = [0.0, 0.0, 0.0]
        if self.line_pair:
            i[self.line_pair[0]], i[self.line_pair[1]] = self.i_line, -self.i_line
        return i

    def inverter_state(self):
        """Snapshot for the inverter view: true phase currents (not the measured ones) and switching data."""
        if self.motor_type == "IM":
            ial, ibe = self.i1, self.i2
        else:
            c, s = math.cos(self.theta), math.sin(self.theta)
            ial, ibe = self.i1 * c - self.i2 * s, self.i1 * s + self.i2 * c
        ia = ial
        ib = -0.5 * ial + HALF_SQRT3 * ibe
        ic = -0.5 * ial - HALF_SQRT3 * ibe
        return {"duty": self.duty, "gates": self.gates, "vdc": self.vdc, "i": (ia, ib, ic), "i_ab": (ial, ibe),
                "v_ref": self.v_app, "pwm_method": "DTC switch vector" if self.method == "DTC" else self.pwm_method,
                "vmax": self.pwm_voltage_limit(self.vdc),
                "brake": self.brake_on, "open": self.open_circuit and not self.gates,
                "pwm_freq": 1 / self.k["ts"], "if_phase": self.if_phase if self.gates else None,
                "line_i": tuple(self.line_currents()), "line_pair": self.line_pair, "v_rect": self.v_rect,
                "precharge": self.precharge, "line_off": self.faults["power_loss"],
                "phase_lost": self.faults["input_phase_loss"]}

    def status(self):
        rpm = self.w / RPM_TO_RAD
        text = STATE_TEXT[self.state]
        if self.state in ("STOPPING", "DC_BRAKE", "EM_WAIT", "EM_ENGAGING", "EM_BRAKE") and self.last_stop_mode:
            label = {"RAMP": "Ramp", "COAST": "Coast", "DC_BRAKE": "DC brake",
                     "RAMP_EM_BRAKE": "Ramp + EM brake"}[self.last_stop_mode]
            text = f"Stopping ({label})"
        return {
            "state": self.state, "text": text + (f": {self.fault}" if self.fault else ""),
            "t": self.t, "rpm": rpm, "vdc": self.vdc, "te": self.te, "detected": self.detected_rpm,
            "bus_limited": self.bus_limited and self.gates, "brake": self.brake_on,
            "em_brake": self.em_brake_applied,
            "pos": self.pos, "est_rpm": self.w_est / RPM_TO_RAD if self.sensorless else None,
            # Speed the drive itself uses (observer, encoder feedback or V/Hz f_out - slip); none with gates off.
            "drive_rpm": self.sig["speed_est"] if self.gates else None,
            "if_phase": self.if_phase if self.gates and self.sensorless and self.motor_type == "PMSM" else None,
            "econ": self.econ < 0.99 and self.gates and self.method == "SVC",
            "slip_hz": self.slip_hz if self.method not in ("FV", "DTC") and self.gates else None,
        }
