/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

// Host self-test for the 6-thruster vectored mixer.  This is not part of the
// firmware build; it only checks the vehicle-independent mixer maths on a PC.
//
// Build (from the ArduPilot root, one command):
//   g++ -std=c++11 -O2 -Wall -Wextra -I libraries
//       Tools/sub_vectored6/vectored6_selftest.cpp
//       libraries/AP_Motors/AP_Motors6DOF_Vectored6.cpp
//       -o vectored6_selftest
//   ./vectored6_selftest

#include <AP_Motors/AP_Motors6DOF_Vectored6.h>

#include <math.h>
#include <stdio.h>

static int failures;

static void check(bool condition, const char *message)
{
    if (!condition) {
        printf("FAIL: %s\n", message);
        failures++;
    }
}

static uint32_t rng_state = 0x12345678;

static float frand()
{
    rng_state = rng_state * 1664525u + 1013904223u;
    return ((rng_state >> 8) & 0xFFFFFF) / float(0x1000000);
}

static float max_abs(const float *values, uint8_t count)
{
    float result = 0.0f;
    for (uint8_t i = 0; i < count; i++) {
        result = fmaxf(result, fabsf(values[i]));
    }
    return result;
}

static void test_mixer()
{
    float mix[AP_Motors6DOF_Vectored6::NUM_MOTORS][AP_Motors6DOF_Vectored6::NUM_AXES];
    const bool built = AP_Motors6DOF_Vectored6::build(mix);
    check(built, "mixer matrix built");
    if (!built) {
        return;
    }

    printf("mixer matrix (rows motors 1-6, columns surge/sway/heave/roll/pitch/yaw):\n");
    for (uint8_t motor = 0; motor < AP_Motors6DOF_Vectored6::NUM_MOTORS; motor++) {
        for (uint8_t axis = 0; axis < AP_Motors6DOF_Vectored6::NUM_AXES; axis++) {
            printf("% .5f ", mix[motor][axis]);
        }
        printf("\n");
    }

    // One axis at a time: every column must reach exactly full scale on at
    // least one motor, without saturating.
    for (uint8_t axis = 0; axis < AP_Motors6DOF_Vectored6::NUM_AXES; axis++) {
        float cmd[AP_Motors6DOF_Vectored6::NUM_AXES] = {};
        float out[AP_Motors6DOF_Vectored6::NUM_MOTORS];
        cmd[axis] = 1.0f;
        const AP_Motors6DOF_Vectored6::MixResult result =
            AP_Motors6DOF_Vectored6::mix(mix, cmd, out);
        check(fabsf(max_abs(out, AP_Motors6DOF_Vectored6::NUM_MOTORS) - 1.0f) < 1.0e-5f,
              "axis command reaches full scale");
        check(!result.saturated, "single axis command does not saturate");
    }

    // Spot checks for the signs of the physical layout
    {
        float cmd[AP_Motors6DOF_Vectored6::NUM_AXES] = {};
        float out[AP_Motors6DOF_Vectored6::NUM_MOTORS];

        cmd[AP_Motors6DOF_Vectored6::AXIS_HEAVE_UP] = 1.0f;
        AP_Motors6DOF_Vectored6::mix(mix, cmd, out);
        check(fabsf(out[0] + 1.0f) < 1.0e-5f && fabsf(out[1] + 1.0f) < 1.0e-5f &&
              fabsf(out[2] - 1.0f) < 1.0e-5f && fabsf(out[3] - 1.0f) < 1.0e-5f,
              "full heave drives the four corner thrusters");
        check(fabsf(out[4]) < 1.0e-6f && fabsf(out[5]) < 1.0e-6f,
              "full heave leaves the side thrusters at neutral");
        float wrench[AP_Motors6DOF_Vectored6::NUM_AXES];
        AP_Motors6DOF_Vectored6::wrench_from_motors(out, wrench);
        check(fabsf(wrench[AP_Motors6DOF_Vectored6::AXIS_HEAVE_UP] - 2.828427f) < 1.0e-4f,
              "full heave produces 2.83 units of upward thrust");

        cmd[AP_Motors6DOF_Vectored6::AXIS_HEAVE_UP] = 0.0f;
        cmd[AP_Motors6DOF_Vectored6::AXIS_YAW] = 1.0f;
        AP_Motors6DOF_Vectored6::mix(mix, cmd, out);
        check(fabsf(out[4] + 1.0f) < 1.0e-5f && fabsf(out[5] - 1.0f) < 1.0e-5f,
              "positive yaw reverses the left thruster and runs the right one");
        for (uint8_t motor = 0; motor < 4; motor++) {
            check(fabsf(out[motor]) < 1.0e-6f, "yaw uses only the side thrusters");
        }
    }

    // Scale factors that the normalised mixer must reproduce
    const float axis_scale[AP_Motors6DOF_Vectored6::NUM_AXES] = {
        2.0f, 2.828427f, 2.828427f, 0.306667f, 0.254558f, 0.24f
    };

    float worst_error = 0.0f;
    for (int n = 0; n < 20000; n++) {
        float cmd[AP_Motors6DOF_Vectored6::NUM_AXES];
        float out[AP_Motors6DOF_Vectored6::NUM_MOTORS];
        for (uint8_t axis = 0; axis < AP_Motors6DOF_Vectored6::NUM_AXES; axis++) {
            cmd[axis] = 2.0f * frand() - 1.0f;
        }
        const AP_Motors6DOF_Vectored6::MixResult result =
            AP_Motors6DOF_Vectored6::mix(mix, cmd, out);

        check(max_abs(out, AP_Motors6DOF_Vectored6::NUM_MOTORS) <= 1.0001f,
              "motor output never exceeds full scale");

        float wrench[AP_Motors6DOF_Vectored6::NUM_AXES];
        AP_Motors6DOF_Vectored6::wrench_from_motors(out, wrench);

        if (!result.horizontal_limited && !result.saturated) {
            for (uint8_t axis = 0; axis < AP_Motors6DOF_Vectored6::NUM_AXES; axis++) {
                worst_error = fmaxf(worst_error, fabsf(wrench[axis] - axis_scale[axis] * cmd[axis]));
            }
        } else if (result.horizontal_limited && !result.saturated) {
            // attitude and heave must still match exactly
            for (uint8_t axis = AP_Motors6DOF_Vectored6::AXIS_HEAVE_UP;
                 axis < AP_Motors6DOF_Vectored6::NUM_AXES; axis++) {
                worst_error = fmaxf(worst_error, fabsf(wrench[axis] - axis_scale[axis] * cmd[axis]));
            }
            // surge and sway may only be reduced
            check(fabsf(wrench[AP_Motors6DOF_Vectored6::AXIS_SURGE]) <=
                  fabsf(axis_scale[AP_Motors6DOF_Vectored6::AXIS_SURGE] * cmd[AP_Motors6DOF_Vectored6::AXIS_SURGE]) + 1.0e-4f,
                  "surge is not amplified when prioritised");
            check(fabsf(wrench[AP_Motors6DOF_Vectored6::AXIS_SWAY]) <=
                  fabsf(axis_scale[AP_Motors6DOF_Vectored6::AXIS_SWAY] * cmd[AP_Motors6DOF_Vectored6::AXIS_SWAY]) + 1.0e-4f,
                  "sway is not amplified when prioritised");
        }
    }
    printf("worst wrench reconstruction error: %.3g\n", worst_error);
    check(worst_error < 2.0e-3f, "mixer reconstructs the requested wrench");
}

int main()
{
    test_mixer();

    if (failures != 0) {
        printf("%d check(s) failed\n", failures);
        return 1;
    }
    printf("all checks passed\n");
    return 0;
}
