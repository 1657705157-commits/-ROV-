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

/// @file AP_Motors6DOF_Vectored6.cpp
/// @brief Mixer for the six-thruster vectored ROV frame

#include "AP_Motors6DOF_Vectored6.h"

const AP_Motors6DOF_Vectored6::MotorGeometry &AP_Motors6DOF_Vectored6::geometry(uint8_t motor)
{
    // ArduPilot body frame: x forward, y right, z down.  The source table is
    // in the user frame (x forward, y left, z up), hence the sign changes on
    // y and z.  Directions are unit vectors; cos(45deg) = 0.70710678.
    static const MotorGeometry motors[NUM_MOTORS] = {
        { 0.090f, -0.115f,  0.000f,  0.0f,        0.70710678f,  0.70710678f }, // 1 front-left
        { 0.090f,  0.115f,  0.000f,  0.0f,       -0.70710678f,  0.70710678f }, // 2 front-right
        {-0.090f, -0.115f,  0.000f,  0.0f,        0.70710678f, -0.70710678f }, // 3 rear-left
        {-0.090f,  0.115f,  0.000f,  0.0f,       -0.70710678f, -0.70710678f }, // 4 rear-right
        { 0.000f, -0.120f, -0.065f, -1.0f,        0.0f,          0.0f        }, // 5 left
        { 0.000f,  0.120f, -0.065f, -1.0f,        0.0f,          0.0f        }, // 6 right
    };
    return motors[motor];
}

bool AP_Motors6DOF_Vectored6::build_wrench_matrix(float wrench[NUM_AXES][NUM_MOTORS])
{
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        const MotorGeometry &g = geometry(i);

        // Force part
        wrench[0][i] = g.dx;
        wrench[1][i] = g.dy;
        wrench[2][i] = g.dz;

        // Torque part, r x F
        wrench[3][i] = g.y * g.dz - g.z * g.dy;
        wrench[4][i] = g.z * g.dx - g.x * g.dz;
        wrench[5][i] = g.x * g.dy - g.y * g.dx;

        // A thrust vector must have unit length
        const float len = sqrtf(g.dx * g.dx + g.dy * g.dy + g.dz * g.dz);
        if (fabsf(len - 1.0f) > 1.0e-4f) {
            return false;
        }
    }
    return true;
}

bool AP_Motors6DOF_Vectored6::invert(const float matrix[NUM_AXES][NUM_MOTORS],
                                     float inverse[NUM_MOTORS][NUM_AXES])
{
    // Gauss-Jordan elimination with partial pivoting on a 6x12 augmented matrix
    float aug[NUM_MOTORS][2 * NUM_AXES];
    for (uint8_t row = 0; row < NUM_MOTORS; row++) {
        for (uint8_t col = 0; col < NUM_AXES; col++) {
            aug[row][col] = matrix[row][col];
            aug[row][col + NUM_AXES] = (row == col) ? 1.0f : 0.0f;
        }
    }

    for (uint8_t col = 0; col < NUM_AXES; col++) {
        // find the largest pivot in this column
        uint8_t pivot = col;
        float pivot_value = fabsf(aug[col][col]);
        for (uint8_t row = col + 1; row < NUM_MOTORS; row++) {
            const float value = fabsf(aug[row][col]);
            if (value > pivot_value) {
                pivot_value = value;
                pivot = row;
            }
        }
        if (pivot_value < 1.0e-6f) {
            return false;
        }
        if (pivot != col) {
            for (uint8_t k = 0; k < 2 * NUM_AXES; k++) {
                const float tmp = aug[col][k];
                aug[col][k] = aug[pivot][k];
                aug[pivot][k] = tmp;
            }
        }

        // normalise the pivot row
        const float scale = 1.0f / aug[col][col];
        for (uint8_t k = 0; k < 2 * NUM_AXES; k++) {
            aug[col][k] *= scale;
        }

        // eliminate the other rows
        for (uint8_t row = 0; row < NUM_MOTORS; row++) {
            if (row == col) {
                continue;
            }
            const float factor = aug[row][col];
            if (fabsf(factor) < 1.0e-9f) {
                continue;
            }
            for (uint8_t k = 0; k < 2 * NUM_AXES; k++) {
                aug[row][k] -= factor * aug[col][k];
            }
        }
    }

    for (uint8_t row = 0; row < NUM_MOTORS; row++) {
        for (uint8_t col = 0; col < NUM_AXES; col++) {
            inverse[row][col] = aug[row][col + NUM_AXES];
        }
    }
    return true;
}

bool AP_Motors6DOF_Vectored6::build(float mix[NUM_MOTORS][NUM_AXES])
{
    float wrench[NUM_AXES][NUM_MOTORS];
    if (!build_wrench_matrix(wrench)) {
        return false;
    }

    float inverse[NUM_MOTORS][NUM_AXES];
    if (!invert(wrench, inverse)) {
        return false;
    }

    // Normalise each axis so that a +-1 command drives at least one motor to
    // its limit, and flip the heave axis so positive means upwards (the
    // wrench matrix is down-positive).
    for (uint8_t axis = 0; axis < NUM_AXES; axis++) {
        float max_abs = 0.0f;
        for (uint8_t motor = 0; motor < NUM_MOTORS; motor++) {
            const float value = fabsf(inverse[motor][axis]);
            if (value > max_abs) {
                max_abs = value;
            }
        }
        if (max_abs < 1.0e-6f) {
            return false;
        }
        const float scale = 1.0f / max_abs;
        for (uint8_t motor = 0; motor < NUM_MOTORS; motor++) {
            const float value = inverse[motor][axis] * scale;
            mix[motor][axis] = (axis == AXIS_HEAVE_UP) ? -value : value;
        }
    }

    // Verify that the mixer reconstructs the intended (scaled) wrench.  This
    // catches an ill-conditioned or mistyped geometry at start-up.
    for (uint8_t axis = 0; axis < NUM_AXES; axis++) {
        for (uint8_t row = 0; row < NUM_AXES; row++) {
            float value = 0.0f;
            for (uint8_t motor = 0; motor < NUM_MOTORS; motor++) {
                value += wrench[row][motor] * mix[motor][axis];
            }
            const bool diagonal = (row == axis);
            if (diagonal) {
                // heave is reported up-positive, so its wrench entry is negative
                const bool sign_ok = (axis == AXIS_HEAVE_UP) ? (value < 0.0f) : (value > 0.0f);
                if (!sign_ok || fabsf(value) < 1.0e-4f) {
                    return false;
                }
            } else if (fabsf(value) > 1.0e-3f) {
                return false;
            }
        }
    }
    return true;
}

AP_Motors6DOF_Vectored6::MixResult AP_Motors6DOF_Vectored6::mix(const float mix[NUM_MOTORS][NUM_AXES],
                                                                const float cmd[NUM_AXES],
                                                                float motor_out[NUM_MOTORS])
{
    MixResult result = { 1.0f, false, false };

    // Split the command into the part that is traded away on saturation
    // (surge and sway) and everything else (heave, roll, pitch, yaw).
    float horizontal[NUM_MOTORS];
    float rest[NUM_MOTORS];
    for (uint8_t motor = 0; motor < NUM_MOTORS; motor++) {
        horizontal[motor] = mix[motor][AXIS_SURGE] * cmd[AXIS_SURGE] +
                            mix[motor][AXIS_SWAY] * cmd[AXIS_SWAY];
        rest[motor] = mix[motor][AXIS_HEAVE_UP] * cmd[AXIS_HEAVE_UP] +
                      mix[motor][AXIS_ROLL] * cmd[AXIS_ROLL] +
                      mix[motor][AXIS_PITCH] * cmd[AXIS_PITCH] +
                      mix[motor][AXIS_YAW] * cmd[AXIS_YAW];
    }

    // Largest fraction of the horizontal command that keeps every motor
    // within +-1.  For each motor |rest + k * horizontal| <= 1 gives an
    // interval of valid k values; the smallest upper bound wins.
    float k = 1.0f;
    for (uint8_t motor = 0; motor < NUM_MOTORS; motor++) {
        if (fabsf(horizontal[motor]) > 1.0e-6f) {
            const float k0 = (-1.0f - rest[motor]) / horizontal[motor];
            const float k1 = (1.0f - rest[motor]) / horizontal[motor];
            const float upper = k0 > k1 ? k0 : k1;
            if (upper < k) {
                k = upper;
            }
        } else if (fabsf(rest[motor]) > 1.0f) {
            k = 0.0f;
        }
    }
    if (k < 0.0f) {
        k = 0.0f;
    }
    if (k > 1.0f) {
        k = 1.0f;
    }
    result.horizontal_limited = (k < 1.0f);

    // Final motor outputs and a whole-command scale if even the prioritised
    // solution does not fit (for example full heave plus full pitch).
    float max_abs = 0.0f;
    for (uint8_t motor = 0; motor < NUM_MOTORS; motor++) {
        motor_out[motor] = rest[motor] + k * horizontal[motor];
        const float value = fabsf(motor_out[motor]);
        if (value > max_abs) {
            max_abs = value;
        }
    }
    if (max_abs > 1.0f) {
        result.scale = 1.0f / max_abs;
        result.saturated = true;
        for (uint8_t motor = 0; motor < NUM_MOTORS; motor++) {
            motor_out[motor] *= result.scale;
        }
    }
    return result;
}

void AP_Motors6DOF_Vectored6::wrench_from_motors(const float motor_out[NUM_MOTORS], float wrench[NUM_AXES])
{
    for (uint8_t axis = 0; axis < NUM_AXES; axis++) {
        wrench[axis] = 0.0f;
    }
    for (uint8_t motor = 0; motor < NUM_MOTORS; motor++) {
        const MotorGeometry &g = geometry(motor);
        const float thrust = motor_out[motor];
        wrench[AXIS_SURGE] += g.dx * thrust;
        wrench[AXIS_SWAY] += g.dy * thrust;
        // report vertical force as up-positive
        wrench[AXIS_HEAVE_UP] -= g.dz * thrust;
        wrench[AXIS_ROLL] += (g.y * g.dz - g.z * g.dy) * thrust;
        wrench[AXIS_PITCH] += (g.z * g.dx - g.x * g.dz) * thrust;
        wrench[AXIS_YAW] += (g.x * g.dy - g.y * g.dx) * thrust;
    }
}
