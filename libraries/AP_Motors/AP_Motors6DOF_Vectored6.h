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

/// @file AP_Motors6DOF_Vectored6.h
/// @brief Mixer for the six-thruster vectored ROV frame
///
/// Vehicle geometry, given in the user frame (x forward, y left, z up,
/// millimetres) and converted to the ArduPilot body frame (x forward,
/// y right, z down, metres) inside this file:
///
///   motor 1  (+90, +115, 0)  thrust (0, -1, -1)   front-left,  right+down
///   motor 2  (+90, -115, 0)  thrust (0, +1, -1)   front-right, left+down
///   motor 3  (-90, +115, 0)  thrust (0, -1, +1)   rear-left,   right+up
///   motor 4  (-90, -115, 0)  thrust (0, +1, +1)   rear-right,  left+up
///   motor 5  (  0, +120, 65) thrust (-1, 0, 0)    left,        backwards
///   motor 6  (  0, -120, 65) thrust (-1, 0, 0)    right,       backwards
///
/// The four corner thrusters are angled 45 degrees in the body y-z plane
/// (heave plus roll/pitch/yaw authority), the two side thrusters are aligned
/// with the x axis (surge plus yaw).  The 6x6 wrench matrix is invertible, so
/// the frame is fully actuated in six degrees of freedom.
///
/// This file deliberately has no ArduPilot dependencies so that the mixer can
/// be built and checked on a host (see Tools/sub_vectored6).
#pragma once

#include <math.h>
#include <stdint.h>

class AP_Motors6DOF_Vectored6 {
public:
    static constexpr uint8_t NUM_MOTORS = 6;
    static constexpr uint8_t NUM_AXES = 6;

    // Virtual control axes, all in the range -1 to +1
    enum Axis : uint8_t {
        AXIS_SURGE = 0,     // +x, forward
        AXIS_SWAY,          // +y, right
        AXIS_HEAVE_UP,      // -z, up
        AXIS_ROLL,          // positive roll, right side down
        AXIS_PITCH,         // positive pitch, nose up
        AXIS_YAW,           // positive yaw, nose right
    };

    struct MixResult {
        // scale applied to the complete command vector after prioritisation
        float scale;
        // true if surge/sway were reduced to keep the mixer inside its limits
        bool horizontal_limited;
        // true if the outputs still had to be scaled after that
        bool saturated;
    };

    // Build the normalised mixer M, mapping control axes to motor thrust:
    //   out[i] = sum over j of mix[i][j] * cmd[j]
    // Each column is scaled so that a full-scale command on that axis uses
    // the full range of at least one motor.  Returns false if the geometry
    // cannot be inverted.
    static bool build(float mix[NUM_MOTORS][NUM_AXES]);

    // Apply the mixer.  If the requested six-axis command cannot be produced,
    // surge and sway are reduced first (they do not affect attitude or depth),
    // and only then is the complete command scaled down.
    static MixResult mix(const float mix[NUM_MOTORS][NUM_AXES],
                         const float cmd[NUM_AXES],
                         float motor_out[NUM_MOTORS]);

    // Wrench produced by the given motor thrusts.  Order is
    // [Fx, Fy, F_up, Mx, My, Mz], with force in units of one motor's maximum
    // thrust and torque in units of max thrust * metre.
    static void wrench_from_motors(const float motor_out[NUM_MOTORS], float wrench[NUM_AXES]);

private:
    struct MotorGeometry {
        float x;
        float y;
        float z;
        float dx;
        float dy;
        float dz;
    };

    // ArduPilot body frame, metres and unit direction vectors
    static const MotorGeometry &geometry(uint8_t motor);
    static bool build_wrench_matrix(float wrench[NUM_AXES][NUM_MOTORS]);
    static bool invert(const float matrix[NUM_AXES][NUM_MOTORS], float inverse[NUM_MOTORS][NUM_AXES]);
};
