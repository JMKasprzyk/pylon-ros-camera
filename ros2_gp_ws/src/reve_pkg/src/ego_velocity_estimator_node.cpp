#include <Eigen/Dense>
#include "reve_pkg/data_types.hpp"
#include "reve_pkg/ego_velocity_estimator_node.hpp"


namespace reve_pkg {

EgoVelocityEstimatorNode::EgoVelocityEstimatorNode(const rclcpp::NodeOptions& options)
: rclcpp::Node("reve_ego_velocity_node", options)
{
  // load config parameters
  config_ = load_reve_ros_params(*this);

  // ROS topics as parameteres
  det_topic_   = this->declare_parameter<std::string>("detection_list_topic", "/radar_front/detection_list");
  cloud_topic_ = this->declare_parameter<std::string>("cloud_out_topic", "/radar_front/points");
  ego_vel_topic_ = this->declare_parameter<std::string>("ego_velocity_topic", "/reve/ego_velocity");
  inliers_cloud_topic_ = this->declare_parameter<std::string>("inlier_cloud_out_topic", "/reve/pointcloud_inliers");
 
  // Publisher
  pub_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(cloud_topic_, 5);
  pub_inliers_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(inliers_cloud_topic_, 5);
  pub_vel_ = this->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(ego_vel_topic_, 5);
  // Subscriber
  sub_det_ = this->create_subscription<ars548_messages::msg::DetectionList>(
    det_topic_, rclcpp::SensorDataQoS(),
    std::bind(&EgoVelocityEstimatorNode::detectionListCb, this, std::placeholders::_1));

  //construct the reve core estimator
  reve_estimator_.setConfig(config_);

  RCLCPP_INFO(this->get_logger(), "[REVE] node up. Sub: %s  Pub: %s, %s, %s", det_topic_.c_str(),
                      cloud_topic_.c_str(), ego_vel_topic_.c_str(), inliers_cloud_topic_.c_str());
}

void EgoVelocityEstimatorNode::detectionListCb(const ars548_messages::msg::DetectionList::SharedPtr msg)
{
  pcl::PointCloud<RadarPointCloudType>raw_cloud;
  ars548DetectionListToPcl(*msg, raw_cloud, config_, false); // false := no gating
  sensor_msgs::msg::PointCloud2 raw_cloud_msg;
  pclToPointCloud2(raw_cloud, msg->header, raw_cloud_msg);
  pub_cloud_->publish(raw_cloud_msg);

  pcl::PointCloud<RadarPointCloudType> inliers_cloud;
  Vector3x1 ego_vel; Matrix3x3 cov_matrix;

  reve_estimator_.estimateEgoVelocity(*msg, ego_vel, cov_matrix, inliers_cloud);

  const std::string frame_id = msg->header.frame_id.empty() ? base_frame_ : msg->header.frame_id;

  sensor_msgs::msg::PointCloud2 out_inliers_pc2;
  pclToPointCloud2(inliers_cloud, msg->header, out_inliers_pc2);
  pub_inliers_cloud_->publish(out_inliers_pc2);

  //publish velocity as TwistWithCovariance
  auto twist_msg = build_twist_cov(msg->header, frame_id, ego_vel, cov_matrix);
  pub_vel_->publish(twist_msg);

}

geometry_msgs::msg::TwistWithCovarianceStamped EgoVelocityEstimatorNode::build_twist_cov(
  const std_msgs::msg::Header& in_header, const std::string& frame_id,
  const Vector3x1 v_lin, const Matrix3x3 P_v)
{
  geometry_msgs::msg::TwistWithCovarianceStamped msg;
  msg.header = in_header;
  msg.header.frame_id = frame_id;

  auto& twc = msg.twist;

  twc.twist.linear.x = v_lin.x();
  twc.twist.linear.y = v_lin.y();
  twc.twist.linear.z = v_lin.z();
  twc.twist.angular.x = 0.0;
  twc.twist.angular.y = 0.0;
  twc.twist.angular.z = 0.0;

  // Fill 6x6 covariance (row-major): indices [0..5] = [vx, vy, vz, wx, wy, wz]
  Eigen::Map<Eigen::Matrix<double,6,6, Eigen::RowMajor>> C(twc.covariance.data());
  C.setZero();                        // clear cov matrix
  C.topLeftCorner<3,3>() = P_v;       // populate lin velocity part of Cov matrix
  C.block<3,3>(3,3).setConstant(1e6); // ang-vel unknow => set huge variance
  return msg;
}

} // namespace reve_pkg

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(reve_pkg::EgoVelocityEstimatorNode)

