#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <std_msgs/msg/header.hpp>
#include <ars548_messages/msg/detection_list.hpp>

#include "reve_pkg/config_ros.hpp"
#include "reve_pkg/radar_point_cloud.hpp"
#include "reve_pkg/ego_velocity_estimator.hpp"

namespace reve_pkg {

class EgoVelocityEstimatorNode : public rclcpp::Node {
public:
  explicit EgoVelocityEstimatorNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
  ReveConfig config_;
  //subs/pubs
  rclcpp::Subscription<ars548_messages::msg::DetectionList>::SharedPtr sub_det_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr pub_vel_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_inliers_cloud_;

  // node paramters
  std::string det_topic_;
  std::string cloud_topic_;
  std::string ego_vel_topic_;
  std::string inliers_cloud_topic_;

  std::string base_frame_;

  //reve_core estimator
  RadarEgoVelocityEstimator reve_estimator_;

  //callbacks
  void detectionListCb(const ars548_messages::msg::DetectionList::SharedPtr msg);

  // herlper: to package v_r and Cov_v_r into TwistWithCovariancec msg
  static geometry_msgs::msg::TwistWithCovarianceStamped build_twist_cov(
                                                        const std_msgs::msg::Header& in_header,
                                                        const std::string& frame_id,
                                                        const Vector3x1 v_lin, const Matrix3x3 P_v);
};

} // namespace reve_pkg
