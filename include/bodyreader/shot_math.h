// The formulas behind the camera moves. There is no ROS in here, so they can be tested on any computer.
//
// Directions follow ROS: forward, left and a turn to the left are positive.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace cinematography {

inline double limit(double value, double low, double high) {
  return std::max(low, std::min(high, value));
}

// Speed of the Mecanum base in its own frame, in m/s and rad/s.
struct BaseVelocity {
  double forward = 0;
  double left = 0;
  double turn = 0;
};

// Keeps the person at a set distance and in the middle of the picture.
class FollowController {
 public:
  struct Gains {
    double kp_linear, kd_linear;
    double kp_angular, kd_angular;
  };

  FollowController(const Gains& gains, double distance) : gains_(gains), distance_(distance) {}

  // `forward` and `left` say where the person is, in metres from the camera.
  // Call it at a steady rate (the node uses 20 Hz): the D terms work on the change since the last call.
  BaseVelocity update(double forward, double left) {
    double distance_error = forward - distance_;
    // left / forward is close to the angle. Right in front of the camera it means nothing.
    double side_error = forward > 0.1 ? left / forward : 0;

    // Small errors count as none, or the base would never stand still.
    if (std::abs(distance_error) < 0.08) distance_error = 0;
    if (std::abs(side_error) < 0.02) side_error = 0;

    BaseVelocity v;
    v.forward = limit(gains_.kp_linear * distance_error +
                          gains_.kd_linear * (distance_error - last_distance_error_),
                      -0.7, 0.7);
    v.turn = limit(gains_.kp_angular * side_error +
                       gains_.kd_angular * (side_error - last_side_error_),
                   -1.5, 1.5);

    last_distance_error_ = distance_error;
    last_side_error_ = side_error;
    return v;
  }

 private:
  Gains gains_;
  double distance_;
  double last_distance_error_ = 0;
  double last_side_error_ = 0;
};

// Circles around the person: slides sideways at a steady speed, holds the radius, and turns to face them.
// `forward` and `left` say where the person is, in metres from the middle of the base.
inline BaseVelocity orbit(double forward, double left, double radius, double speed) {
  BaseVelocity v;
  v.forward = limit(1.0 * (std::hypot(forward, left) - radius), -0.5, 0.5);
  v.left = limit(speed, -0.5, 0.5);
  v.turn = limit(2.5 * std::atan2(left, forward), -1.5, 1.5);
  return v;
}

// A map as ROS publishes it: one byte per cell, row by row. -1 is unknown, 0 is free, 100 is occupied.
struct Grid {
  const std::int8_t* cells;
  int width, height;
  double resolution;          // metres per cell
  double origin_x, origin_y;  // where the corner of the first cell is
};

// How far it is from (x, y) to a wall, an unknown cell or the edge of the map. Looks at most 10 m ahead.
inline double freeDistance(const Grid& grid, double x, double y, double angle) {
  double free = 0;
  for (int step = 0; step * grid.resolution < 10.0; ++step) {
    const double distance = step * grid.resolution;
    const double column = std::floor((x + distance * std::cos(angle) - grid.origin_x) / grid.resolution);
    const double row = std::floor((y + distance * std::sin(angle) - grid.origin_y) / grid.resolution);
    if (column < 0 || column >= grid.width || row < 0 || row >= grid.height) break;

    const int cell = grid.cells[static_cast<int>(row) * grid.width + static_cast<int>(column)];
    if (cell < 0 || cell > 50) break;
    free = distance;
  }
  return free;
}

// Free space around the robot, in metres.
struct FreeSpace {
  double front, left, back, right;
};

inline FreeSpace lookAround(const Grid& grid, double x, double y, double heading) {
  const double quarter = std::acos(-1.0) / 2;
  return {freeDistance(grid, x, y, heading), freeDistance(grid, x, y, heading + quarter),
          freeDistance(grid, x, y, heading + 2 * quarter), freeDistance(grid, x, y, heading - quarter)};
}

enum class Shot { kOrbit, kTracking };

// An orbit needs more than 2 m on every side. With less room, the robot tracks the person instead.
inline Shot chooseShot(const FreeSpace& space) {
  const double least = std::min(std::min(space.front, space.back), std::min(space.left, space.right));
  return least > 2.0 ? Shot::kOrbit : Shot::kTracking;
}

// A shot only moves the shoulder (joint 2) and the elbow (joint 3). Angles are in radians.
struct ArmPose {
  double shoulder, elbow;
};

constexpr ArmPose kShotStart{-0.65, 0.15};
constexpr ArmPose kShotEnd{-0.45, 0.10};

inline ArmPose between(const ArmPose& from, const ArmPose& to, double share) {
  return {from.shoulder + share * (to.shoulder - from.shoulder), from.elbow + share * (to.elbow - from.elbow)};
}

// All six joints. Joint 4, the wrist, follows the shoulder and the elbow.
//
// This was meant to hold the camera's angle, but in the vendor's model of the arm the shoulder turns the other way
// round from the elbow and the wrist. So the camera tilts up while the shoulder rises, see cameraTilt(). The shots
// were tuned on the robot with this movement in them, so it stays.
inline std::array<double, 6> armJoints(const ArmPose& pose, double wrist_offset) {
  const double wrist = limit(wrist_offset - pose.shoulder - pose.elbow, -0.6, 1.2);
  return {{0, pose.shoulder, pose.elbow, wrist, 0, 0}};
}

// How far the camera looks up from level, by the vendor's model of the arm (mini_mec_six_arm.urdf).
inline double cameraTilt(const std::array<double, 6>& joints) {
  return std::acos(-1.0) / 2 - (-joints[1] + joints[2] + joints[3]);
}

// Goes from 0 to 1 with a smooth start and a smooth stop.
inline double ease(double t) { return t * t * (3 - 2 * t); }

// How fast ease() rises at t.
inline double easeRate(double t) { return 6 * t * (1 - t); }

}  // namespace cinematography
