# Standalone Motor replay

Run these commands from this directory with GCC and GNU Make. On Windows use
`mingw32-make`. Plain `make` runs the resistive-load consumer.

```sh
make virtual
make virtual SCENARIO=speed CSV="speed response.csv"
make virtual SCENARIO=hall
make virtual SCENARIO=encoder NUMERIC=FIXED
make virtual SCENARIO=sensorless BACKEND=SMO PRELOAD=1
make virtual SCENARIO=dual BACKEND=FLUX
make virtual SCENARIO=fault OVERCURRENT=1
```

### Follow one frame

[virtual_motor.c](virtual_motor.c) calls the same Motor API as a board.
The host advances the plant to the ADC sample time, services position in
`Run`, then calls `Step` to consume the currents and submit PWM. For a
command issued at sample k the first current response is at k+1 with
`PRELOAD=0`, or k+2 with `PRELOAD=1`. Start loads neutral duty before opening
the bridge. Stop discards the shadow register. The physical voltage uses
the DC bus during the applied interval. Motor retains the bus snapshot from
submission for its observer model.

[sim_pmsm.c](sim_pmsm.c) defines two SI profiles. A is a 24 V, four-pole-pair
motor with low inertia. B is a 48 V, seven-pole-pair motor with higher resistance
and inertia. Each run copies the plant and the controller parameters by value.
Change the copied plant to introduce a parameter mismatch. Its dq equations
include unequal inductances, magnet and reluctance torque, viscous and Coulomb
friction and signed shaft load. One control frame contains four RK4 substeps.
During bridge-off coasting the example idealizes the phase currents as zero.

| Scene | What to observe |
| --- | --- |
| `current` | Separate +0.10 and −0.10 PU current commands from rest. The printed Id/Iq are plant currents in amperes. |
| `speed` | POSITION speed step, running reversal and load application/removal. |
| `hall`, `encoder` | The same speed commands pass through real Hall or Encoder components using timestamped raw levels or counts. |
| `sensorless` | SMO, Flux or FLOAT EKF drives the motor through alignment, forced ramp, capture and load change. Keep `POSITION=0` for a pure sensorless run. Truth is read by the scoring code. |
| `dual` | A, B, A in one executable with fresh Motor, Port, sensors and PWM history for each run. Choose POSITION or a sensorless backend. |
| `fault` | Inject ADC failure, PWM rejection and external trip. With `OVERCURRENT=1` the software protection build also exercises a sustained current spike. |

CSV rows include time in seconds, SI currents and mechanical speed, electrical
turns, wrapped electrical error in degrees, applied phase duty, interval bus
voltage, startup stage, fault bits and accepted Id/Iq and speed commands in PU. Sensor parameters in the virtual Port
select encoder resolution (decoded counts per revolution), offset, inversion,
missed updates, Hall sector boundaries, raw layout and XOR normalization.
The model also exposes encoder index crossings. Timing and current samples
are deterministic. Board-specific dead time, sampling windows and magnetic
saturation require separate measurements.

### Reproduce the quantitative checks

```sh
make virtual-regression CHECK=model PRELOAD=0
make virtual-regression CHECK=model PRELOAD=1
make virtual-regression CHECK=model PRELOAD=0
make virtual-pair BACKEND=SMO PRELOAD=1
make virtual-matrix
```

The [regression](../../tests/motor/virtual_motor_regression_test.c) uses the
real Motor, Feedback and example Port. The full matrix checks both delays,
FLOAT/FIXED for POSITION, SMO and Flux, and FLOAT for EKF. `virtual-pair`
compares results with each executable's own plant reference. Set
`CHECK=tracking` to focus on the closed-loop measurements during integration.
The default `CHECK=all` also requires the frozen Hall timeout behavior and
locked-rotor acquisition failure. The matrix enables software overcurrent in
its POSITION builds. Host build products are keyed by backend, numeric type,
software overcurrent and PWM delay.

At the default 20 kHz the locked-axis d/q oracle covers samples 1–40. The
rotating-voltage convergence check compares the same waveform over 400 samples.
Both motors use 0.10 PU current commands. At 80–100 ms the maximum relative Iq
error must be below 2%, and absolute Id below 0.005 PU. The speed test checks
three 100 ms holding windows around the positive step, reversal and recovery,
and 50 ms continuously at the current-command limit under overload.

The sensorless runs start at 0.11 mechanical rad and request ±0.45 PU
with 0.077 PU starting current. The final 7–8 s window checks valid samples,
physical speed and the shortest electrical error against plant angle.
Limits are 5° RMS, 10° peak and 2% physical speed error. FLOAT/FIXED
comparisons allow 1% of target speed and 2° difference in RMS angle error.
A repeated A run must reproduce its original terminal speed and RMS.
Locked-start rejection covers an unobservable rotor during acquisition.
Magnetic flux can persist at zero speed, so use a separate motion criterion
when a project requires running stall detection.

### Exercise the library configuration and resistance measurement

The default `make` target runs a separate [resistive-load replay](consumer.c).
With `IDENTIFY=1`, it compares the resistance measured through Motor with the
known load of 1.2 PU. To inspect tests of four identification operations on
a motor model, see the [identification regression](../../tests/motor/motor_identification_plant_test.c).

`BACKEND` accepts `NONE`, `POSITION`, `SMO`, `HFI`, `FLUX`, and
`EKF`. Selecting a backend enables the required provider. The
`POSITION`, `SMO`, `HFI`, `FLUX`, and `EKF` flags also allow compiling
secondary providers. `IDENTIFY=1` runs the Rs experiment through Motor, and
`MODEL_UPDATE=1` exercises applying a model while stopped. EKF needs FLOAT.
The default trig implementation is `TRIG=LUT`. `TRIG=LIBM` needs FLOAT, and
`TRIG=EXTERNAL` uses the direct Port implementation supplied by this example.
The same preprocessor settings apply to the example and every library
translation unit.

The replay selects the bundled motor template at build time. To use a project
profile, pass `MFOC_MOTOR_CONFIG=path/to/my_motor.h` to Make here. The path
can also be absolute. The replay and library use the selected header in the
same build. [Motor configuration template](../../port/template/motor_template.h)

The single-threaded Port simulates a star-connected resistive load for one
interval per submitted PWM frame. It supplies fresh current, a stationary
position for POSITION builds, a clock, and PWM gate state. POSITION additionally
compares interleaved Motor instances with an isolated replay. The other
profiles exercise forced rotation or HFI acquisition on this simulated load.
Use the observer tests and board validation for lock and handover behavior.
The host-only external trig binding uses libm to simulate a target adapter.

The Makefile uses the same `mfoc.mk` source manifest as the board build.
The full link uses standard C memory and math routines, the host C runtime,
and compiler runtime helpers.
