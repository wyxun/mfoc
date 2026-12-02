# Standalone Motor replay

From this directory, run `make` with a host GCC and GNU Make. Use
`mingw32-make` on Windows. The default runs one FLOAT POSITION build.

```sh
make NUMERIC=FIXED BACKEND=POSITION IDENTIFY=1
make NUMERIC=FLOAT BACKEND=SMO
make virtual NUMERIC=FLOAT
make virtual NUMERIC=FIXED
```

### Follow a current command through Motor

Start with `make virtual NUMERIC=FLOAT`. In `run_direction`, the application
initializes Motor, sets the d/q current reference, starts the bridge, then
calls `Run` and `Step` once per simulated frame. The Port applies the last
PWM duty to an equal-inductance PMSM model and returns three phase currents.
POSITION feedback supplies the model's electrical angle and speed. The
model and PI settings for this example are in [virtual_motor.c](virtual_motor.c).

Each run starts from rest and lasts 0.1 s. The output `iq` is the **requested**
current in PU. `mechanical speed` is the resulting model speed in rad/s.
With the supplied settings, commands of +0.10 and −0.10 PU give about +76
and −76 rad/s. The assertions check signed acceleration and bridge shutdown.
Current tracking error, a reversal while running and speed-loop settling
are outside the coverage of this example.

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
