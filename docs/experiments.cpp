// Closed-loop experiments with the node's own control functions (shot_math.h).
//
// The base is a kinematic model: it moves exactly as commanded. As on the robot, the controller runs at 20 Hz and
// the body tracker sees the person from a camera 6 cm in front of the middle of the base.
//
//   c++ -std=c++14 -O2 -Iinclude docs/experiments.cpp -o experiments && ./experiments docs/data
#include <cstdio>
#include <random>
#include <string>

#include <bodyreader/shot_math.h>

using namespace cinematography;

const double kControlStep = 0.05;     // s
const double kCameraForward = 0.06;   // m
const double kRadius = 2.0;           // m
const double kTargetDistance = 2.0;   // m
const FollowController::Gains kGains{0.8, 0.5, 2.5, 1.0};

struct Robot {
  double x, y, heading;

  // Where a point of the room is, seen from the middle of the base.
  void see(double px, double py, double* forward, double* left) const {
    const double dx = px - x, dy = py - y;
    *forward = dx * std::cos(heading) + dy * std::sin(heading);
    *left = -dx * std::sin(heading) + dy * std::cos(heading);
  }

  void move(const BaseVelocity& v, double seconds) {
    const int steps = 50;
    for (int i = 0; i < steps; ++i) {
      const double dt = seconds / steps, c = std::cos(heading), s = std::sin(heading);
      x += dt * (v.forward * c - v.left * s);
      y += dt * (v.forward * s + v.left * c);
      heading += dt * v.turn;
    }
  }
};

double distance(const Robot& r, double px, double py) { return std::hypot(px - r.x, py - r.y); }

// The person stands at (0, 0) and the robot circles them. `noise` is the standard deviation of the tracker, in metres.
template <class Each>
void circle(double start, double speed, double noise, double seconds, std::mt19937* random, Each each) {
  Robot robot{-start, 0, 0};
  std::normal_distribution<double> error(0, 1);
  for (int k = 0; k * kControlStep < seconds; ++k) {
    double forward, left;
    robot.see(0, 0, &forward, &left);
    each(k * kControlStep, std::hypot(forward, left), std::atan2(left, forward));
    if (noise > 0) {
      forward += noise * error(*random);
      left += noise * error(*random);
    }
    robot.move(orbit(forward, left, kRadius, speed), kControlStep);
  }
}

int main(int argc, char** argv) {
  const std::string out = argc > 1 ? std::string(argv[1]) + "/" : "";

  // Range and bearing after a start at the wrong distance.
  FILE* f = std::fopen((out + "orbit_start.csv").c_str(), "w");
  std::fprintf(f, "start_m,seconds,range_m,bearing_deg\n");
  for (double start : {1.4, 1.7, 2.0, 2.3, 2.6})
    circle(start, 0.2, 0, 12, nullptr, [&](double t, double range, double bearing) {
      std::fprintf(f, "%.1f,%.2f,%.5f,%.4f\n", start, t, range, bearing * 180 / std::acos(-1.0));
    });
  std::fclose(f);

  // Range error at the end of a shot, for different speeds of the base.
  f = std::fopen((out + "orbit_speed.csv").c_str(), "w");
  std::fprintf(f, "speed_mps,range_error_m,bearing_deg\n");
  for (int i = 1; i <= 10; ++i) {
    double range = 0, bearing = 0;
    circle(kRadius, 0.05 * i, 0, 30, nullptr, [&](double, double r, double b) { range = r, bearing = b; });
    std::fprintf(f, "%.2f,%.6f,%.4f\n", 0.05 * i, range - kRadius, bearing * 180 / std::acos(-1.0));
  }
  std::fclose(f);

  // Root-mean-square range error of a 30 s shot when the tracker is noisy, 200 shots for each level.
  f = std::fopen((out + "orbit_noise.csv").c_str(), "w");
  std::fprintf(f, "noise_m,rmse_mean_m,rmse_std_m,shots\n");
  std::mt19937 random(1);
  for (int i = 0; i <= 10; ++i) {
    const int shots = 200;
    double sum = 0, squares = 0;
    for (int shot = 0; shot < shots; ++shot) {
      double error = 0;
      int n = 0;
      circle(kRadius, 0.2, 0.01 * i, 30, &random, [&](double, double r, double) { error += (r - kRadius) * (r - kRadius), ++n; });
      const double rmse = std::sqrt(error / n);
      sum += rmse, squares += rmse * rmse;
    }
    const double mean = sum / shots;
    std::fprintf(f, "%.2f,%.6f,%.6f,%d\n", 0.01 * i, mean, std::sqrt(std::max(0.0, squares / shots - mean * mean)), shots);
  }
  std::fclose(f);

  // The robot follows a person who walks straight away from it. The distance counts from the camera.
  f = std::fopen((out + "follow_walk.csv").c_str(), "w");
  std::fprintf(f, "walk_mps,seconds,range_m\n");
  for (int i = 0; i <= 12; ++i) {
    const double walk = 0.05 * i;
    Robot robot{-(kTargetDistance + kCameraForward), 0, 0};
    FollowController follower(kGains, kTargetDistance);
    double person = 0;
    for (int k = 0; k * kControlStep < 20; ++k) {
      double forward, left;
      robot.see(person, 0, &forward, &left);
      std::fprintf(f, "%.2f,%.2f,%.5f\n", walk, k * kControlStep, forward - kCameraForward);
      robot.move(follower.update(forward - kCameraForward, left), kControlStep);
      person += walk * kControlStep;
    }
  }
  std::fclose(f);
}
