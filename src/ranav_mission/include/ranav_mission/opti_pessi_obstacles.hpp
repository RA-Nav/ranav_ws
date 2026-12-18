// The obstacles OptiPessiController keeps out of, from the tracks of autoware_multi_object_tracker (see
// opti_pessi_obstacle_bridge.cpp for the node), and the camera and lidar obstacles merged into one set (see
// opti_pessi_obstacle_fusion.cpp). No ROS graph here: messages and transforms in, a message out.
#pragma once

#include <Eigen/Geometry>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <legged_controllers/msg/obstacle_array.hpp>

#include <string>

namespace ranav_mission {

// True if the most probable class of the track is PEDESTRIAN.
bool isPedestrian(const autoware_perception_msgs::msg::TrackedObject& track);

// The pedestrians of `tracks` within max_range of `sensor` (x y in the frame of the tracks) as HUMAN obstacles, brought
// to `frame` by `to_frame` (frame <- frame of the tracks), with the stamp of the tracks. The controller has no type for
// the other classes, and takes type and position only.
legged_controllers::msg::ObstacleArray toObstacles(const autoware_perception_msgs::msg::TrackedObjects& tracks,
                                                   const Eigen::Isometry3d& to_frame, const std::string& frame,
                                                   const Eigen::Vector2d& sensor, double max_range);

// The cone in front of the camera where its detector replaces the lidar.
struct CameraView {
  double half_fov = 0.0;   // [rad] half of the horizontal field of view, around the x axis of the camera frame
  double min_range = 0.0;  // [m] horizontal distance from the camera: closer, the lidar keeps the obstacle (the
                           // depth has no valid pixels there)
  double max_range = 0.0;  // [m] farther, the lidar keeps the obstacle
};

// True if `p` (in a camera frame with x forward, z up, as camera_color_frame of realsense-ros) lies in `view`: the
// angle of its horizontal projection from x within half_fov, its horizontal distance within [min_range, max_range].
bool inCameraView(const Eigen::Vector3d& p, const CameraView& view);

// One set out of two, for a controller that replaces its obstacles with each message: all of `camera`, and the
// obstacles of `lidar` that lie outside `view` (camera_from_frame: camera frame <- frame of the two arrays) and are
// farther than merge_distance from every camera obstacle (one person seen by both at the edge of the view takes one
// slot). Header of `lidar`, the later stamp of the two.
legged_controllers::msg::ObstacleArray fuseObstacles(const legged_controllers::msg::ObstacleArray& camera,
                                                     const legged_controllers::msg::ObstacleArray& lidar,
                                                     const Eigen::Isometry3d& camera_from_frame,
                                                     const CameraView& view, double merge_distance);

}  // namespace ranav_mission
