#pragma once
#include <Eigen/Dense>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>

#include <ars548_messages/msg/detection_list.hpp>
#include <ars548_messages/msg/detection.hpp>

#include "reve_pkg/config.hpp"
#include "reve_pkg/data_types.hpp"

namespace reve_pkg {

constexpr inline double deg2rad(double deg) noexcept { return deg * M_PI / 180.0; }

struct RadarPointCloudType {
  PCL_ADD_POINT4D;          // x,y,z + padding
  float azimuth_angle;      // [rad] 
  float elevation_angle;    // [rad] 
  float v_doppler_mps;      // [m/s]
  float radial_dist;        // [m]
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

bool constants_filter(const ars548_messages::msg::Detection& detection, const ReveConfig& cfg);

// DetectionList msg -> custom PCL point_cloud 
bool ars548DetectionListToPcl(const ars548_messages::msg::DetectionList& detection_list_msg,
                            pcl::PointCloud<RadarPointCloudType>& out_pcl_point_cloud,
                            const ReveConfig& cfg, bool gating = true);

// custom PCL point_cloud -> PointCloud2
void pclToPointCloud2(const pcl::PointCloud<RadarPointCloudType>& point_cloud,
                      const std_msgs::msg::Header& header,
                      sensor_msgs::msg::PointCloud2& out_msg);

AlignedVector<Target> pclToTargets(const pcl::PointCloud<RadarPointCloudType>& point_cloud,
                                   const ReveConfig& cfg);

// RadarPointCloudType targetToPclPoint(const reve_pkg::Target& det, const reve_pkg::targetIndex index);
reve_pkg::RadarPointCloudType targetToPclPoint(const Target det);


// inline void write_row(Eigen::Matrix<double, Eigen::Dynamic, 4>& A, int i,
//                       double r_x, double r_y, double r_z, double v_d);

inline void write_row(Eigen::Matrix<double, Eigen::Dynamic, 4>& A, int i,
                      double r_x, double r_y, double r_z, double v_d)
{
  A(i,0) = r_x; A(i,1) = r_y; A(i,2) = r_z; A(i,3) = v_d;
}

// Build the [R|d] = [r_x r_y r_z v_d] matrix
Eigen::MatrixXd buildRadarData(const AlignedVector<Target>& targets);
Eigen::MatrixXd buildRadarData(const pcl::PointCloud<RadarPointCloudType>& pcl_point_cloud);
} // namespace reve_pkg
