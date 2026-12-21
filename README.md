# Motor Parameters and Drive Control

An interactive educational desktop application built with Python and Tkinter. It needs Python 3.10 or later with Tkinter; no additional packages are required.

On Windows, double-click `run.bat`. It creates `.venv` on the first run and then starts the HIL-style simulator using that environment. The simulator's **Steady-State Analyzer** button opens the steady-state application.

![HIL bench simulator: induction motor under V/Hz control with live scopes](docs/images/screenshot.png)

Alternatively, from the project folder, run:

```powershell
python -m vfd_sim.ui.hil_app          # HIL-style real-time simulator
python -m vfd_sim.ui.steady_state_app # steady-state analyzer
```

## Project layout

```text
run.bat                      Windows launcher (creates .venv, starts the simulator)
vfd_sim/
  models/motor_models.py     Steady-state IM and PMSM models, parameter definitions
  engine/simulation.py       Lumped speed-loop simulation used by the analyzer
  engine/hil_engine.py       Switching-level real-time drive simulator
  ui/hil_app.py              HIL-style simulator window
  ui/inverter_view.py        Inverter page: IGBT switching, current paths, space vector
  ui/theme.py                Shared colours and fonts
  ui/steady_state_app.py     Steady-state analyzer window
tests/                       Unit tests (models, analyzer simulation, HIL control modes)
```

Select a motor type and a **Loaded Start** or **Flying Start** scenario. Move the simulation sliders or type values to recompute the full time history automatically. Scroll the parameter panel to see all inputs and their descriptions. Use the tabs to switch between steady-state and time-domain plots. Invalid input displays an error while retaining the last valid plots.

## HIL simulator control structure

**Power → Protection** keeps independent UV (minus %) and OV (plus %) sliders relative to `sqrt(2) × AC line voltage` (line-to-line RMS). The brake chopper on threshold is also a plus-% slider under **Power → Brake chopper**. The calculated thresholds are displayed in DC volts; injected line sag does not lower the protection reference. When changing to another nominal supply, use **Reset** to initialize the capacitor at the new voltage.

**Motor → Load config...** opens the project's `motor config` folder while the drive is stopped.
Select a LabVIEW `.IM`, `.IPM`, `.SPM` or `._SPM` file, review the electrical parameters, then confirm.
Import resets the simulation history and selects the required motor type; it does not import drive protection, AC supply, mechanical load, I/O mappings or lookup tables. IM leakage inductances are the winding totals minus Lm. PM Ke is interpreted as line-line RMS V/kRPM; for nonsalient SPM torque/current profiles the preview identifies the estimated flux. If pole counts disagree, the motor model's Pr value is shown and used instead of the nameplate count.

The configuration bar follows the drive object model: **Motor → Method → Feedback → Mode**. Invalid combinations are adjusted automatically and logged.

| Method | Motors | Feedback | Modes |
| --- | --- | --- | --- |
| V/Hz (CT, VT or custom curve, start/run boost, slip compensation) | IM | none | Velocity |
| Sensorless Vector (flux-up, IR compensation, slip compensation; optional light-load flux reduction via Control → SVC economizer, off by default) | IM | none | Velocity |
| Flux Vector (FOC, field-oriented current control) | IM, PM | Encoder or sensorless observer | Velocity, Torque, Position (encoder only) |
| Direct Torque Control (DTC, switching table) | IM, PM | Encoder | Velocity, Torque, Position |

DTC estimates stator flux from measured currents, motor parameters and encoder feedback. Flux and torque errors select an inverter switching state directly at a fixed 16 kHz decision rate; this is **not** a fixed switching frequency. DTC bypasses PWM selection, the d/q current PI loops and the flying-start search. The encoder supplies speed at start. The Flux scope shows stator flux reference, estimate and plant magnitude in this method.

- **Torque mode** uses speed-limited adjustable torque (SLAT): the torque reference is applied until the speed regulator, limited at the speed command, demands less.
- **Position mode** follows a trapezoidal point-to-point profile with a proportional position loop feeding the speed loop.
- **Ramp + EM brake:** the drive ramps down, then commands an idealized mechanical brake below **EM brake apply speed** (default 30 rpm). If necessary it coasts until that speed; while the configurable **engage time** elapses the brake is not yet applied. If the inverter was still modulating when engagement was commanded, it continues with a zero-speed command during engagement. After stopping, Start waits for the configurable **release time** before releasing the brake and starting the drive. The two delays default to 2 s, matching the reference object's defaults. **EM brake torque** (default 20 N·m) is an idealized friction/holding torque. Torque support during release, gravity loads, brake failures, source arbitration and safety interlocks are not modeled. A drive trip does not automatically apply this brake.
- **DC brake:** injects a regulated stationary current into the IM or PMSM model. Configure its level, duration and optional zero-speed automatic off under **Operate → DC brake**. For PMSM this produces a fixed magnetic field: torque changes with rotor angle and may accelerate, align or oscillate the rotor, rather than reliably brake or hold it. The d/q current traces during injection use the stationary injection axis, not the PM rotor axis. This simplified controller is not the reference firmware; excessive injection can trip overcurrent. At the end of injection, the motor can still be moving and coast.
- **Brake energy** combines the modeled brake-resistor dissipation, negative electromagnetic conversion power during DC braking, and mechanical-brake friction energy. Integration runs at the plant time step, independent of the scope window. Separate **EM brake power** and **EM brake energy** scopes show only mechanical friction power (W) and cumulative energy (J); holding at zero speed consumes no modeled mechanical energy. Reset clears the accumulated values.
- **Efficiency / PF** displays filtered motor-terminal power factor and electromagnetic conversion efficiency estimates, not measured line-input power factor or net shaft efficiency. Harmonic distortion is omitted from Scope until spectral analysis is implemented; unavailable mode-dependent samples show `---` rather than fabricated values.
- **Thermal model:** first-order motor and inverter temperatures use estimated copper and semiconductor losses, adjustable ambient temperature, thermal resistances and time constants. IM stator and rotor resistances and PMSM stator resistance change with temperature; PMSM magnet flux uses an adjustable linear temperature coefficient. Controllers and observers retain their nominal parameters. Iron loss, cooling-speed effects, detailed junction dynamics and irreversible demagnetization are not modeled. Overtemperature protection is enabled by default with adjustable illustrative motor (150 °C) and IGBT (125 °C) thresholds under **Power → Thermal model and protection**. These defaults are not equipment ratings or safety settings; configure from the actual equipment. Reset initializes both temperatures to ambient.
- **Flying start (IM):** after the delay, the drive sweeps the output frequency from above the speed command down to zero and detects the rotor speed where the estimated air-gap power changes sign. The search voltage is regulated so the current stays near 30 % of rated magnetizing current; this keeps the search from dragging a stationary or slowly turning rotor. Results below 5 % of rated frequency count as zero speed, because the air-gap power is too small there to be reliable. The sweep covers the forward direction only: a rotor turning in reverse is not detected correctly. The drive then starts near zero speed. PM motors detect speed from back-EMF with the gates off.
- **Drive est. speed** (header card) is the speed the drive itself uses: the observer estimate (sensorless), encoder feedback, or output frequency minus estimated slip (V/Hz, SVC). It shows `---` while the gates are off. Compare it with **Speed**, the true rotor speed.
- **Sensorless observers:** IM uses a rotor-flux MRAS; PM uses an active-flux estimator with a PLL. PM sensorless starts with an I/f sequence (align, open-loop current, closed loop above the transition speed).
- **PM alignment method** (Control tab → PM sensorless start):
  - **Static, Pole Align:** a DC current step (optional ramp) held for the align hold time; ia is a square block and ib = ic = −ia/2. The rotor turns to 0°. Near 180° the torque is small, so a stiction load can stop alignment, as on a real bench.
  - **Static, Six Pole:** six short voltage pulses (0°, 180°, 60°, 240°, 120°, 300°). Magnet saturation lowers Ld along the north pole, so that pulse gives the largest current; the first harmonic of the six peaks estimates the rotor angle without moving it. Set the start angle with **Initial rotor angle (PM)**.
  - Scopes shade the SIX POLE, ALIGN and I/f phases.
- **Inverter tab:** shows the six IGBTs, gate states, conducting IGBT or diode per phase, true phase-current direction, DC-link current (motoring or regen), brake chopper, the active space vector on the hexagon and one PWM period with the gate waveforms. Move **Instant in PWM period** or enable **Animate sweep** to step through the switching states.
- With PMSM gates off, the idealized antiparallel diodes can resume conducting when back-EMF exceeds the DC bus. Regeneration can charge the bus, activate the brake chopper or trip overvoltage; the fixed-step commutation model is approximate.
- **Control → Modulation → PWM method** changes the modulation at the next control period without restarting. **SVPWM** (default) centers the three duties; **Sine PWM (SPWM)** uses no common offset. **DPWM-MIN** clamps the lowest phase low (zero state 000); **DPWM-MAX** clamps the highest phase high (zero state 111). These two variants are derived by assigning all zero-vector time to one rail, not by reproducing a vendor algorithm. In the linear range the same feasible command gives the same average line voltage but different gate patterns. The phase-peak voltage limit is Vdc/2 for SPWM and Vdc/√3 for the other three. See 劉昌煥《交流電機控制》 §§3.3–3.4 (PDF pp. 99–115) for sinusoidal modulation, zero vectors and voltage utilization.
- Scope groups **Position**, **Speed observer** and **Orientation error** show the effect of each structure.
- **Brake states** shows the chopper and EM brake on/off states; **Startup phase** tracks the Six Pole, Align and I/f startup stages.
- With the inverter disabled, Scope hides inactive speed and flux estimates while retaining plant flux. The line-voltage average uses actual terminal voltage accumulated within the current PWM period, including diode conduction or open-circuit back-EMF; d/q voltages are controller commands.
- **Scopes → Last trip** pauses to inspect the latest protection event: measured channel, trigger value, threshold, time and pre-trip control state. A red marker locates the event in the available 80 ms before / 20 ms after it (resolution follows the scope sampling interval). **Fault Reset** retains the snapshot; simulation **Reset** or structure changes clear it.
- **Scope navigation:** **Pause / Resume Live** above the plots controls the same simulation clock as the main **Pause / Run** button. Dragging back in a waveform or the **Time history** scrollbar pauses both; dragging history back to its newest edge resumes live tracking. **Resume Live**, **Run**, or the lower **Live** button returns to the latest data without starting a stopped motor or clearing a trip. The mouse wheel zooms all four time axes without changing the run/pause state (20 ms–10 s live). **Last trip** can also be zoomed and panned within its capture. Live history retains up to 20,000 samples; zooming cannot recreate detail that was not recorded.
- **Phase A sensor** overlays the plant current and sensor signal, including any injected offset. **Phase currents** shows plant values. The **Power** group reports electromagnetic conversion power `Te × ω`, not net mechanical shaft output.
- Limitations: sensorless performance degrades near zero speed; a short SVC boost filter (< 100 ms) can become unstable, which is intentional for demonstration. The algorithms are simplified interpretations of the reference specifications, not Rockwell firmware.

## Models and limitations

- **IM:** Balanced three-phase, steady-state, star-equivalent per-phase circuit. Rr' and Llr' are rotor parameters referred to the stator; Lls and Llr' are leakage inductances, not total inductances. At fixed output frequency, torque and line current are plotted from standstill to synchronous speed in the motoring region. The V/f command uses a linear slope plus low-frequency voltage boost, capped at rated voltage. At zero frequency the boost represents a voltage command, not a steady-state torque calculation.
- **PMSM:** Sinusoidal steady-state dq model with constant inductances and magnet flux. At each positive speed, a finite-grid search over `-Imax <= id <= 0` maximizes positive torque subject to current and voltage limits. The plotted dq currents are peak values divided by sqrt(2); line voltage is fundamental line-to-line RMS. Curves break where no operating point is feasible. The search is approximate and does not guarantee a global optimum for every motor topology.
- **Dynamic simulation:** A forward-only, lumped mechanical model uses `J dω/dt = motor torque - load torque - viscous friction`. A ramped speed reference, PI controller with conditional anti-windup, symmetric torque limit and fixed 30 ms torque-response lag are approximations. The ramp time is the time to change speed by the greater of the target and captured speeds. The load steps at the specified time; friction and load oppose forward rotation, and speed is clamped at zero rather than reversing. Mechanical power is electromagnetic torque times speed, not shaft output power.
- Torque capability is approximated from the steady-state motor model at each speed. IM uses the peak motoring torque of a V/f curve at the local electrical frequency, not an actual slip or current controller; it assumes zero forward torque above 400 Hz. PMSM uses a discretized positive-torque envelope. Both assume the same capability for braking and motoring, which is not generally valid. Limits are interpolated from a finite grid; the result is not a detailed electrical transient.
- **Flying Start:** The motor coasts under load for the delay, then its actual speed is captured perfectly and used as the ramp starting point. Speeds below the threshold are treated as zero. There is no modeled search, detection error, synchronization, current-measurement limit, DC injection or brake energy handling. These effects can be significant in a real drive. Loaded Start always starts at zero; its initial spinning speed and flying-start settings are ignored.
- The reference project's Flying Start object exposes mode, delay, zero-speed threshold and other settings, but its inspected application implementation applies configuration; the actual detection and control algorithms are not reproduced here. `components\MotorControl` loads a separate control-model image.
- These are idealized teaching models. They omit inverter current limits (IM), saturation, core loss, heating, PWM, detailed electrical dynamics and protection. Do not use them for equipment tuning, specification guarantees or safety verification. Consult the motor and product documentation for actual parameters.

Run model tests with:

```powershell
python -m unittest discover -s tests -v
```
