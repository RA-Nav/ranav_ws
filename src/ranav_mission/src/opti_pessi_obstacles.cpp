#include "ranav_mission/opti_pessi_obstacles.hpp"

#include <algorithm>
#include <cmath>

namespace ranav_mission {

using autoware_perception_msgs::msg::ObjectClassification;

bool isPedestrian(const autoware_perception_msgs::msg::TrackedObject& track) {
  const auto best = std::max_element(
      track.classification.begin(), track.classification.end(),
      [](const ObjectClassification& a, const ObjectClassification& b) { return a.probability < b.probability; });
  return best != track.classification.end() && best->label == ObjectClassification::PEDESTRIAN;
}

legged_controllers::msg::ObstacleArray toObstacles(const autoware_perception_msgs::msg::TrackedObjects& tracks,
                                                   const Eigen::Isometry3d& to_frame, const std::string& frame,
                                                   const Eigen::Vector2d& sensor, double max_range) {
  legged_controllers::msg::ObstacleArray out;
  out.header.stamp = tracks.header.stamp;
  out.header.frame_id = frame;
  for (const auto& track : tracks.objects) {
    const auto& p = track.kinematics.pose_with_covariance.pose.position;
    // Each obstacle takes a slot of the controller, and its solve time grows with them
    if (!isPedestrian(track) || (Eigen::Vector2d(p.x, p.y) - sensor).norm() > max_range) {
      continue;
    }
    const Eigen::Vector3d position = to_frame * Eigen::Vector3d(p.x, p.y, p.z);
    legged_controllers::msg::Obstacle obstacle;
    obstacle.type = legged_controllers::msg::Obstacle::HUMAN;
    obstacle.position.x = position.x();
    obstacle.position.y = position.y();
    obstacle.position.z = position.z();
    out.obstacles.push_back(obstacle);
  }
  return out;
}

bool inCameraView(const Eigen::Vector3d& p, const CameraView& view) {
  const double range = p.head<2>().norm();
  return range >= view.min_range && range <= view.max_range && std::abs(std::atan2(p.y(), p.x())) <= view.half_fov;
}

legged_controllers::msg::ObstacleArray fuseObstacles(const legged_controllers::msg::ObstacleArray& camera,
                                                     const legged_controllers::msg::ObstacleArray& lidar,
                                                     const Eigen::Isometry3d& camera_from_frame,
                                                     const CameraView& view, double merge_distance) {
  const auto position = [](const legged_controllers::msg::Obstacle& o) {
    return Eigen::Vector3d(o.position.x, o.position.y, o.position.z);
  };
  legged_controllers::msg::ObstacleArray out;
  out.header = lidar.header;
  const auto& camera_stamp = camera.header.stamp;
  const auto& lidar_stamp = lidar.header.stamp;
  if (camera_stamp.sec > lidar_stamp.sec ||
      (camera_stamp.sec == lidar_stamp.sec && camera_stamp.nanosec > lidar_stamp.nanosec)) {
    out.header.stamp = camera.header.stamp;
  }
  out.obstacles = camera.obstacles;
  for (const auto& obstacle : lidar.obstacles) {
    const Eigen::Vector3d p = position(obstacle);
    if (inCameraView(camera_from_frame * p, view)) {
      continue;
    }
    // On the ground plane: the camera puts a person at the centre of the box, the lidar at the centre of the points
    const auto near = [&](const legged_controllers::msg::Obstacle& c) {
      return (position(c) - p).head<2>().norm() < merge_distance;
    };
    if (std::none_of(camera.obstacles.begin(), camera.obstacles.end(), near)) {
      out.obstacles.push_back(obstacle);
    }
  }
  return out;
}

}  // namespace ranav_mission
