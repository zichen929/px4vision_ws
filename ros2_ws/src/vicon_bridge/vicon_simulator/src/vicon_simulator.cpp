#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <stdexcept>
#include <string>

using PoseStamped = geometry_msgs::msg::PoseStamped;

class ViconSimulator : public rclcpp::Node
{
public:
  ViconSimulator() : Node("vicon_simulator")
  {
    const auto world = declare_parameter<std::string>("world", "default");
    model_ = declare_parameter<std::string>("model", "px4vision_0");
    const auto rate = declare_parameter<double>("rate_hz", 50.0);
    if (!std::isfinite(rate) || rate <= 0.0) {
      throw std::invalid_argument("rate_hz must be positive and finite");
    }
    period_ns_ = 1e9 / rate;
    pub_ = create_publisher<PoseStamped>("vicon_pose", 10);
    const auto topic = "/world/" + world + "/pose/info";
    if (!gz_.Subscribe(topic, &ViconSimulator::onPose, this)) {
      throw std::runtime_error("Cannot subscribe to " + topic);
    }
    RCLCPP_INFO(get_logger(), "%s [%s] -> %s at up to %.1f Hz",
                topic.c_str(), model_.c_str(), pub_->get_topic_name(), rate);
  }

private:
  void onPose(const gz::msgs::Pose_V &poses)
  {
    const auto &stamp = poses.header().stamp();
    const int64_t ns = stamp.sec() * 1000000000LL + stamp.nsec();
    // Reset the sampling schedule when the world restarts. Never replay stale poses.
    if (ns <= 0 || ns == last_ns_) {
      return;
    }
    if (ns < last_ns_) {
      next_ns_ = 0;
    }
    last_ns_ = ns;
    if (ns < next_ns_) {
      return;
    }

    for (const auto &pose : poses.pose()) {
      if (pose.name() != model_) {
        continue;
      }
      // Keep Gazebo ENU/FLU. Only vicon_px4_bridge converts to NED/FRD.
      PoseStamped msg;
      msg.header.frame_id = "map";
      msg.header.stamp = rclcpp::Time(ns);
      msg.pose.position.x = pose.position().x();
      msg.pose.position.y = pose.position().y();
      msg.pose.position.z = pose.position().z();
      msg.pose.orientation.w = pose.orientation().w();
      msg.pose.orientation.x = pose.orientation().x();
      msg.pose.orientation.y = pose.orientation().y();
      msg.pose.orientation.z = pose.orientation().z();
      pub_->publish(msg);
      next_ns_ += period_ns_;
      if (next_ns_ <= ns) {
        next_ns_ = ns + period_ns_;
      }
      return;
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Model %s missing from Gazebo poses", model_.c_str());
  }

  std::string model_;
  double period_ns_;
  double next_ns_{0};
  int64_t last_ns_{0};
  rclcpp::Publisher<PoseStamped>::SharedPtr pub_;
  gz::transport::Node gz_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ViconSimulator>());
  rclcpp::shutdown();
  return 0;
}
