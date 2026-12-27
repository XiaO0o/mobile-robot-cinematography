#include <bodyreader/shot_math.h>
#include <gtest/gtest.h>

#include <vector>

using namespace cinematography;

namespace {

const double kPi = std::acos(-1.0);

// Gains and radius from launch/advanced_cinematography.launch.
FollowController launchFollower() { return FollowController({0.8, 0.5, 2.5, 1.0}, 2.0); }

// An empty square room: free inside, a wall around it, unknown behind the wall.
struct Room {
  explicit Room(double half) {
    for (int row = 0; row < 400; ++row) {
      for (int column = 0; column < 400; ++column) {
        const double x = -10 + (column + 0.5) * 0.05, y = -10 + (row + 0.5) * 0.05;
        const double out = std::max(std::abs(x), std::abs(y)) - half;
        cells[row * 400 + column] = out < 0 ? 0 : out < 0.1 ? 100 : -1;
      }
    }
  }
  Grid grid() const { return {cells.data(), 400, 400, 0.05, -10, -10}; }
  std::vector<std::int8_t> cells = std::vector<std::int8_t>(400 * 400);
};

}  // namespace

TEST(Follow, StandsStillWhenThePersonIsWhereTheyShouldBe) {
  FollowController follower = launchFollower();
  const BaseVelocity v = follower.update(2.05, 0.03);
  EXPECT_EQ(v.forward, 0);
  EXPECT_EQ(v.left, 0);
  EXPECT_EQ(v.turn, 0);
}

TEST(Follow, ClosesTheDistanceAndTurnsTowardsThePerson) {
  FollowController follower = launchFollower();
  follower.update(2.5, 0.25);
  const BaseVelocity v = follower.update(2.5, 0.25);  // second call: nothing has changed, so only the P terms are left
  EXPECT_NEAR(v.forward, 0.8 * 0.5, 1e-9);
  EXPECT_NEAR(v.turn, 2.5 * 0.1, 1e-9);
  EXPECT_LT(follower.update(1.5, 0).forward, 0);
  EXPECT_LT(follower.update(2.0, -0.5).turn, 0);
}

TEST(Follow, KeepsToItsLimits) {
  FollowController follower = launchFollower();
  const BaseVelocity v = follower.update(9, 9);
  EXPECT_EQ(v.forward, 0.7);
  EXPECT_EQ(v.turn, 1.5);
}

TEST(Orbit, OnTheCircleItOnlySlidesSideways) {
  const BaseVelocity v = orbit(2.0, 0, 2.0, 0.2);
  EXPECT_NEAR(v.forward, 0, 1e-9);
  EXPECT_NEAR(v.left, 0.2, 1e-9);
  EXPECT_NEAR(v.turn, 0, 1e-9);
}

TEST(Orbit, ThirtySecondsMakeHalfACircle) {
  // A perfect base starts 2.3 m from a person at (0, 0) and gets a new speed every 50 ms, as in the node.
  double x = -2.3, y = 0, heading = 0, swept = 0, last = kPi;
  for (int i = 0; i < 600; ++i) {
    const double forward = -x * std::cos(heading) - y * std::sin(heading);
    const double left = x * std::sin(heading) - y * std::cos(heading);
    const BaseVelocity v = orbit(forward, left, 2.0, 0.2);
    x += 0.05 * (v.forward * std::cos(heading) - v.left * std::sin(heading));
    y += 0.05 * (v.forward * std::sin(heading) + v.left * std::cos(heading));
    heading += 0.05 * v.turn;
    const double angle = std::atan2(y, x);
    swept += std::remainder(angle - last, 2 * kPi);
    last = angle;
    if (i > 100) {
      EXPECT_NEAR(std::hypot(x, y), 2.0, 0.03);
    }
  }
  EXPECT_NEAR(std::abs(swept), 0.2 * 30 / 2.0, 0.1);  // 3 rad, about 172 degrees
}

TEST(FreeSpace, MeasuresTheRoom) {
  const Room room(3.0);
  EXPECT_NEAR(freeDistance(room.grid(), 0.01, 0.01, 0), 3.0, 0.06);
  EXPECT_NEAR(freeDistance(room.grid(), 1.01, 0.01, kPi), 4.0, 0.06);
  EXPECT_NEAR(freeDistance(room.grid(), 0.01, 0.01, kPi / 4), 3.0 * std::sqrt(2), 0.09);
}

TEST(FreeSpace, StopsAtUnknownCellsAndAtTheEdgeOfTheMap) {
  Room room(3.0);
  for (int row = 0; row < 400; ++row) room.cells[row * 400 + 220] = -1;  // unknown from x = 1.0 m
  EXPECT_NEAR(freeDistance(room.grid(), 0.01, 0.01, 0), 1.0, 0.06);

  const std::vector<std::int8_t> free(100 * 100, 0);
  EXPECT_NEAR(freeDistance({free.data(), 100, 100, 0.05, 0, 0}, 2.51, 2.51, 0), 2.5, 0.06);
  EXPECT_EQ(freeDistance({free.data(), 100, 100, 0.05, 0, 0}, -0.02, 2.51, 0), 0);
}

TEST(FreeSpace, DirectionsTurnWithTheRobot) {
  const Room room(3.0);
  const FreeSpace space = lookAround(room.grid(), 1.51, 0.01, kPi / 2);  // facing +y, the near wall is on the right
  EXPECT_NEAR(space.front, 3.0, 0.06);
  EXPECT_NEAR(space.right, 1.5, 0.06);
  EXPECT_NEAR(space.left, 4.5, 0.06);
}

TEST(Choice, OrbitsOnlyWithTwoMetresOnEverySide) {
  EXPECT_EQ(chooseShot({2.1, 2.1, 2.1, 2.1}), Shot::kOrbit);
  EXPECT_EQ(chooseShot({9.0, 9.0, 9.0, 1.9}), Shot::kTracking);
  EXPECT_EQ(chooseShot({1.0, 1.0, 1.0, 1.0}), Shot::kTracking);
}

TEST(Arm, WristFollowsTheShoulderAndTheElbow) {
  EXPECT_NEAR(armJoints(kShotStart, 0.2)[3], 0.70, 1e-9);
  EXPECT_NEAR(armJoints(kShotEnd, 0.2)[3], 0.55, 1e-9);
  EXPECT_EQ(armJoints({-3, 0}, 0.2)[3], 1.2);
}

TEST(Arm, CameraTiltsUpDuringTheMove) {
  EXPECT_NEAR(cameraTilt(armJoints(kShotStart, 0.2)) * 180 / kPi, 4, 0.5);
  EXPECT_NEAR(cameraTilt(armJoints(kShotEnd, 0.2)) * 180 / kPi, 27, 0.5);
}

TEST(Arm, StartsAndStopsGently) {
  EXPECT_EQ(ease(0), 0);
  EXPECT_EQ(ease(0.5), 0.5);
  EXPECT_EQ(ease(1), 1);
  EXPECT_EQ(easeRate(0), 0);
  EXPECT_EQ(easeRate(1), 0);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
