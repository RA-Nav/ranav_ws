// What opti_pessi_obstacle_bridge hands to OptiPessiController for the tracks of autoware_multi_object_tracker, and
// what opti_pessi_obstacle_fusion makes of the camera and lidar obstacles.
#include <gtest/gtest.h>

#include <cmath>

#include "ranav_mission/opti_pessi_obstacles.hpp"

using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::TrackedObject;
using autoware_perception_msgs::msg::TrackedObjects;
using legged_controllers::msg::Obstacle;
using legged_controllers::msg::ObstacleArray;
using ranav_mission::CameraView;
using ranav_mission::fuseObstacles;
using ranav_mission::inCameraView;
using ranav_mission::toObstacles;

namespace {

TrackedObject track(double x, double y, uint8_t label = ObjectClassification::PEDESTRIAN) {
  TrackedObject object;
  ObjectClassification classification;
  classification.label = label;
  classification.probability = 1.0F;
  object.classification.push_back(classification);
  object.kinematics.pose_with_covariance.pose.position.x = x;
  object.kinematics.pose_with_covariance.pose.position.y = y;
  object.kinematics.pose_with_covariance.pose.position.z = 0.87;
  return object;
}

TrackedObjects tracks(std::initializer_list<TrackedObject> objects) {
  TrackedObjects msg;
  msg.header.frame_id = "camera_init";
  msg.header.stamp.sec = 10;
  msg.header.stamp.nanosec = 699999999;
  msg.objects = objects;
  return msg;
}

// camera_init at (1, 2, 0.5) in odom, turned a quarter to the left
const Eigen::Isometry3d kOdomFromCameraInit =
    Eigen::Translation3d(1.0, 2.0, 0.5) * Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ());
const Eigen::Vector2d kSensor(10.0, 5.0);

}  // namespace

TEST(ToObstacles, PedestriansAreHumansInOdomAtTheStampOfTheirTracks) {
  const TrackedObjects in = tracks({track(10.0, 7.0)});
  const ObstacleArray out = toObstacles(in, kOdomFromCameraInit, "odom", kSensor, 10.0);
  EXPECT_EQ(out.header.frame_id, "odom");  // the controller ignores any other frame
  EXPECT_EQ(out.header.stamp, in.header.stamp);
  ASSERT_EQ(out.obstacles.size(), 1u);
  EXPECT_EQ(out.obstacles[0].type, Obstacle::HUMAN);
  EXPECT_NEAR(out.obstacles[0].position.x, -6.0, 1e-9);
  EXPECT_NEAR(out.obstacles[0].position.y, 12.0, 1e-9);
  EXPECT_NEAR(out.obstacles[0].position.z, 1.37, 1e-9);
}

// The controller has no type for the cars and trucks a road model sees, and in a warehouse they are shelves.
TEST(ToObstacles, OtherClassesAreLeftOut) {
  const ObstacleArray out = toObstacles(tracks({track(10.0, 7.0, ObjectClassification::CAR),
                                                track(11.0, 6.0, ObjectClassification::TRUCK), track(9.0, 6.0)}),
                                        kOdomFromCameraInit, "odom", kSensor, 10.0);
  ASSERT_EQ(out.obstacles.size(), 1u);
  EXPECT_NEAR(out.obstacles[0].position.x, -5.0, 1e-9);  // the pedestrian at (9, 6)
  EXPECT_NEAR(out.obstacles[0].position.y, 11.0, 1e-9);
}

// Each obstacle takes a slot of the controller, and its solve time grows with them.
TEST(ToObstacles, PeopleBeyondMaxRangeOfTheSensorAreLeftOut) {
  const ObstacleArray out =
      toObstacles(tracks({track(10.0, 14.5), track(20.5, 5.0)}), kOdomFromCameraInit, "odom", kSensor, 10.0);
  ASSERT_EQ(out.obstacles.size(), 1u);  // 9.5 m and 10.5 m from the sensor
  EXPECT_NEAR(out.obstacles[0].position.x, -13.5, 1e-9);
}

// An empty array clears the obstacles of the controller.
TEST(ToObstacles, NobodyGivesAnEmptyArrayWithTheStampOfTheTracks) {
  const TrackedObjects in = tracks({});
  const ObstacleArray out = toObstacles(in, kOdomFromCameraInit, "odom", kSensor, 10.0);
  EXPECT_TRUE(out.obstacles.empty());
  EXPECT_EQ(out.header.stamp, in.header.stamp);
  EXPECT_EQ(out.header.frame_id, "odom");
}

namespace {

ObstacleArray obstacles(std::initializer_list<std::pair<double, double>> xy, int32_t sec) {
  ObstacleArray msg;
  msg.header.frame_id = "odom";
  msg.header.stamp.sec = sec;
  for (const auto& [x, y] : xy) {
    Obstacle obstacle;
    obstacle.type = Obstacle::HUMAN;
    obstacle.position.x = x;
    obstacle.position.y = y;
    obstacle.position.z = 0.9;
    msg.obstacles.push_back(obstacle);
  }
  return msg;
}

// 69.4 deg (the D435i color imager), from 0.3 to 10 m
const CameraView kView{69.4 * M_PI / 360.0, 0.3, 10.0};

// The camera at (2, 0, 0.4) in odom, looking along odom y
const Eigen::Isometry3d kCameraFromOdom =
    (Eigen::Translation3d(2.0, 0.0, 0.4) * Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ())).inverse();

}  // namespace

TEST(InCameraView, ConeOfTheFovAroundXBetweenTheRanges) {
  EXPECT_TRUE(inCameraView({3.0, 0.0, -0.5}, kView));
  EXPECT_TRUE(inCameraView({3.0, 2.0, 0.0}, kView));    // 33.7 deg
  EXPECT_FALSE(inCameraView({3.0, 2.1, 0.0}, kView));   // 35.0 deg
  EXPECT_FALSE(inCameraView({3.0, -2.1, 0.0}, kView));  // the other side
  EXPECT_FALSE(inCameraView({-3.0, 0.0, 0.0}, kView));  // behind
  EXPECT_FALSE(inCameraView({0.2, 0.0, 0.0}, kView));   // closer than the depth
  EXPECT_FALSE(inCameraView({10.5, 0.0, 0.0}, kView));  // beyond max_range
}

TEST(FuseObstacles, CameraInFrontLidarAllAround) {
  // lidar: one in front of the camera (2, 4), one behind it (2, -3), one to its right beyond the fov (6, 1)
  const ObstacleArray out = fuseObstacles(obstacles({{2.1, 4.0}}, 7), obstacles({{2.0, 4.0}, {2.0, -3.0}, {6.0, 1.0}}, 8),
                                          kCameraFromOdom, kView, 0.5);
  ASSERT_EQ(out.obstacles.size(), 3u);
  EXPECT_NEAR(out.obstacles[0].position.x, 2.1, 1e-9);  // the camera's, not the lidar's in front
  EXPECT_NEAR(out.obstacles[1].position.y, -3.0, 1e-9);
  EXPECT_NEAR(out.obstacles[2].position.x, 6.0, 1e-9);
  EXPECT_EQ(out.header.frame_id, "odom");
  EXPECT_EQ(out.header.stamp.sec, 8);  // the later of the two
}

// The camera sees nobody in front: the lidar ones there are left out all the same.
TEST(FuseObstacles, EmptyCameraClearsTheViewOnly) {
  const ObstacleArray out =
      fuseObstacles(obstacles({}, 9), obstacles({{2.0, 4.0}, {2.0, -3.0}}, 8), kCameraFromOdom, kView, 0.5);
  ASSERT_EQ(out.obstacles.size(), 1u);
  EXPECT_NEAR(out.obstacles[0].position.y, -3.0, 1e-9);
  EXPECT_EQ(out.header.stamp.sec, 9);
}

// A person at the edge of the view, seen by both a little apart, takes one slot.
TEST(FuseObstacles, LidarObstacleNextToACameraOneIsLeftOut) {
  // lidar: 46.8 deg off the camera axis (outside the view), 0.3 m from the camera's; and one at 80.5 deg
  const ObstacleArray out =
      fuseObstacles(obstacles({{-0.9, 3.0}}, 8), obstacles({{-1.2, 3.0}, {-4.0, 1.0}}, 8), kCameraFromOdom, kView, 0.5);
  ASSERT_EQ(out.obstacles.size(), 2u);
  EXPECT_NEAR(out.obstacles[0].position.x, -0.9, 1e-9);
  EXPECT_NEAR(out.obstacles[1].position.x, -4.0, 1e-9);
}
