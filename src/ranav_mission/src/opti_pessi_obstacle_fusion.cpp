// opti_pessi_obstacle_fusion: the people of the camera in front of the robot and those of the lidar all around, as one
// set of obstacles for OptiPessiController (/opti_pessi/obstacles). The controller replaces its obstacles with each
// message, so two publishers of that topic erase each other: here the camera detector (camera_perception
// yolo26_rgbd_detect) and the lidar tracker (lidar_perception people_tracker, or opti_pessi_obstacle_bridge) publish
// on their own topics, and this node merges them. ranav_bringup explore_warehouse_launch.xml starts it with yolo:=true.
//
//   camera_topic     legged_controllers/ObstacleArray  the obstacles of the camera, in obstacles_frame
//   lidar_topic      legged_controllers/ObstacleArray  the obstacles of the lidar, in obstacles_frame
//   obstacles_topic  legged_controllers/ObstacleArray  all those of the camera, and those of the lidar outside the
//                    camera view (the cone of kFovDeg around the x axis of camera_frame, from min_range to
//                    max_range) and farther than merge_distance from the camera ones; one message per input message
//
// The camera view comes from the latest TF camera_frame <- obstacles_frame. The camera only sees in front: when its
// last message is older than max_age (the detector is down, slow, or has no TF and publishes nothing) the lidar
// obstacles go through whole, in the view too; when the lidar's is, the camera ones go alone. Without the TF of the
// camera the lidar ones go through whole too (a person seen by both may then take two slots).

#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "ranav_mission/opti_pessi_obstacles.hpp"

namespace {

using legged_controllers::msg::ObstacleArray;

// Horizontal field of view of the D435i color imager, the image the detector runs on (the depth sees 87 deg, but
// aligned to color it is cropped to this). Not a parameter: a wider cone leaves the people at its edges to nobody.
constexpr double kFovDeg = 69.4;

Eigen::Isometry3d isometryOf(const geometry_msgs::msg::Transform& t) {
  return Eigen::Translation3d(t.translation.x, t.translation.y, t.translation.z) *
         Eigen::Quaterniond(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
}

// The last message of one source and when it came (clock of the node: sim time in simulation and replay).
struct Latest {
  std::optional<ObstacleArray> msg;
  rclcpp::Time received;
};

class OptiPessiObstacleFusion : public rclcpp::Node {
 public:
  OptiPessiObstacleFusion() : Node("opti_pessi_obstacle_fusion") {
    const auto camera_topic = declare_parameter("camera_topic", std::string("/opti_pessi/obstacles/camera"));
    const auto lidar_topic = declare_parameter("lidar_topic", std::string("/opti_pessi/obstacles/lidar"));
    const auto obstacles_topic = declare_parameter("obstacles_topic", std::string("/opti_pessi/obstacles"));
    obstacles_frame_ = declare_parameter("obstacles_frame", std::string("odom"));  // the only frame the controller takes
    camera_frame_ = declare_parameter("camera_frame", std::string("camera_color_frame"));  // x forward, z up
    view_.half_fov = kFovDeg * M_PI / 360.0;
    view_.min_range = declare_parameter("min_range", 0.3);   // [m] the D435i depth starts at about 0.3 m
    view_.max_range = declare_parameter("max_range", 10.0);  // [m] max_depth of yolo26_rgbd_detect
    merge_distance_ = declare_parameter("merge_distance", 0.5);  // [m]
    max_age_ = rclcpp::Duration::from_seconds(declare_parameter("max_age", 0.5));  // [s]

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    publisher_ = create_publisher<ObstacleArray>(obstacles_topic, rclcpp::QoS(1));
    camera_subscription_ = create_subscription<ObstacleArray>(
        camera_topic, rclcpp::QoS(1), [this](ObstacleArray::ConstSharedPtr msg) { onObstacles(*msg, camera_); });
    lidar_subscription_ = create_subscription<ObstacleArray>(
        lidar_topic, rclcpp::QoS(1), [this](ObstacleArray::ConstSharedPtr msg) { onObstacles(*msg, lidar_); });
    RCLCPP_INFO(get_logger(), "%s (camera, %.0f deg around %s) + %s (lidar) -> %s", camera_topic.c_str(),
                kFovDeg, camera_frame_.c_str(), lidar_topic.c_str(), obstacles_topic.c_str());
  }

 private:
  void onObstacles(const ObstacleArray& msg, Latest& source) {
    if (msg.header.frame_id != obstacles_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "obstacles in '%s' left out: they must be in '%s'",
                           msg.header.frame_id.c_str(), obstacles_frame_.c_str());
      return;
    }
    const rclcpp::Time now = get_clock()->now();
    source.msg = msg;
    source.received = now;
    const bool camera = fresh(camera_, now), lidar = fresh(lidar_, now);
    if (!lidar) {
      publish(*camera_.msg);  // this message is the camera's
      return;
    }
    if (!camera) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                           "no camera obstacles for %.1f s: the lidar ones go through in the camera view too",
                           max_age_.seconds());
      publish(*lidar_.msg);
      return;
    }
    Eigen::Isometry3d camera_from_obstacles;
    try {
      camera_from_obstacles =
          isometryOf(tf_buffer_->lookupTransform(camera_frame_, obstacles_frame_, tf2::TimePointZero).transform);
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "no TF %s <- %s, the lidar obstacles go through in the camera view too: %s",
                           camera_frame_.c_str(), obstacles_frame_.c_str(), e.what());
      ObstacleArray both = *lidar_.msg;
      both.obstacles.insert(both.obstacles.end(), camera_.msg->obstacles.begin(), camera_.msg->obstacles.end());
      publish(both);
      return;
    }
    publish(ranav_mission::fuseObstacles(*camera_.msg, *lidar_.msg, camera_from_obstacles, view_, merge_distance_));
  }

  bool fresh(const Latest& source, const rclcpp::Time& now) const {
    // A clock that jumps back (a replay restarted) makes a message from the future: not fresh
    return source.msg && source.received <= now && now - source.received <= max_age_;
  }

  void publish(const ObstacleArray& msg) {
    if (count_publishers(publisher_->get_topic_name()) > 1) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                           "%s has another publisher: each message replaces the obstacles of the other one",
                           publisher_->get_topic_name());
    }
    publisher_->publish(msg);
  }

  std::string obstacles_frame_, camera_frame_;
  ranav_mission::CameraView view_;
  double merge_distance_ = 0.0;
  rclcpp::Duration max_age_{0, 0};
  Latest camera_, lidar_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<ObstacleArray>::SharedPtr publisher_;
  rclcpp::Subscription<ObstacleArray>::SharedPtr camera_subscription_, lidar_subscription_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OptiPessiObstacleFusion>());
  rclcpp::shutdown();
  return 0;
}
