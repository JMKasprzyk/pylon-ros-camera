#pragma once
#include <Eigen/Dense>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <sensor_msgs/msg/point_cloud2.h>
#include <std_msgs/msg/header.hpp>

#include <ars548_messages/msg/detection_list.hpp>
#include <ars548_messages/msg/detection.hpp>

#include "reve_pkg/config.hpp"

#include "reve_pkg/radar_point_cloud.hpp"
#include "reve_pkg/data_types.hpp"


namespace reve_pkg {

class RadarEgoVelocityEstimator
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    //constructor
    RadarEgoVelocityEstimator() = default;

    void setConfig(const ReveConfig& cfg){
        cfg_ = cfg;
        setRansacIter();
    }
    // the method has to be public otherwise the node will not see it
    bool estimateEgoVelocity(const ars548_messages::msg::DetectionList& detection_list_msg,
                                                    reve_pkg::Vector3x1& v_r, reve_pkg::Matrix3x3& Cov_v_r,
                                                    pcl::PointCloud<reve_pkg::RadarPointCloudType>& inliers_point_cloud);

private:
    // members:
    ReveConfig cfg_{};
    std::size_t ransac_iter_{0}; 

    // methods:
    void setRansacIter()
    {
    ransac_iter_ = static_cast<std::size_t>((std::log(1.0 - cfg_.success_prob))/
                        std::log(1.0 - std::pow(1.0 - cfg_.outlier_prob, cfg_.N_ransac_points)));
    }

    bool solve3DRansacLsq(const Eigen::Ref<const Eigen::Matrix<double,Eigen::Dynamic, 4>>& radar_data,
                          reve_pkg::Vector3x1& v_r, reve_pkg::Matrix3x3& Cov_v_r, std::vector<uint32_t>& inlier_idx_best);

    bool solve3DVelocityLsq(const Eigen::Ref<const Eigen::Matrix<double, Eigen::Dynamic, 4>>& radar_data,
                            reve_pkg::Vector3x1& v_r, reve_pkg::Matrix3x3& Cov_v_r, bool estimate_uncertainty=true);

};
} // namespace reve_pkg


