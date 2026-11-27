# sub_vectored6

Host-side self-test for the vehicle-independent piece of the 6-thruster
vectored ArduSub build:

- `libraries/AP_Motors/AP_Motors6DOF_Vectored6.*` — geometric 6x6 mixer

The mixer has no ArduPilot or HAL dependencies, so it can be compiled with a
normal host compiler.  This is a maths/test harness, not firmware.

## Build and run

From the ArduPilot root:

```bash
g++ -std=c++11 -O2 -Wall -Wextra -I libraries \
    Tools/sub_vectored6/vectored6_selftest.cpp \
    libraries/AP_Motors/AP_Motors6DOF_Vectored6.cpp \
    -o vectored6_selftest
./vectored6_selftest
```

Expected tail:

```
worst wrench reconstruction error: 4.52e-007
all checks passed
```

The program exits non-zero if any check fails.

## What is checked

- the 6x6 wrench matrix builds and inverts;
- every virtual axis reaches full scale on at least one motor;
- a full heave command drives only the four corner thrusters, all upwards;
- a positive yaw command uses only the two side thrusters;
- 20,000 random six-axis commands never exceed +-1 on any motor;
- unsaturated commands reconstruct the requested wrench exactly (to float
  precision);
- when the command is too large, surge/sway are reduced first and attitude and
  heave stay exact; otherwise the whole command is scaled.

## Changing the geometry

Edit `geometry()` in
`libraries/AP_Motors/AP_Motors6DOF_Vectored6.cpp` (ArduPilot body frame, metres,
unit thrust direction).  Rebuild and rerun this test; a mistyped geometry makes
`build()` fail or the reconstruction checks fail.
