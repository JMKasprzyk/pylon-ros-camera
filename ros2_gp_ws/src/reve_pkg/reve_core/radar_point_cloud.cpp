#ifndef PCL_NO_PRECOMPILE
#define PCL_NO_PRECOMPILE
#endif
#include <cmath>

#include <pcl/PCLPointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>

#include "reve_pkg/radar_point_cloud.hpp"
#include "reve_pkg/data_types.hpp"

// using namespace reve_pkg;

//clang format off
POINT_CLOUD_REGISTER_POINT_STRUCT(reve_pkg::RadarPointCloudType,
    (float, x, x) (float, y, y) (float, z, z)
    (float, azimuth_angle, azimuth_angle) (float, elevation_angle, elevation_angle) 
    (float, v_doppler_mps, v_doppler_mps) (float, radial_dist, radial_dist))
//clang format on
namespace reve_pkg{

bool constants_filter(const ars548_messages::msg::Detection& detection, const ReveConfig& cfg_)
{
  if (detection.u_invalidflags == 0 && detection.f_range > cfg_.min_dist && detection.f_range < cfg_.max_dist &&
              std::fabs(detection.f_azimuthangle) < deg2rad(cfg_.azimuth_thresh_deg) &&
              std::fabs(detection.f_elevationangle) < deg2rad(cfg_.elevation_thresh_deg))
              {
                return true;
              }
              else {
                return false;
              }
}

bool ars548DetectionListToPcl(const ars548_messages::msg::DetectionList& detection_list_msg,
                            pcl::PointCloud<RadarPointCloudType>& out_pcl_point_cloud,
                            const ReveConfig& cfg, bool gating)
{
    out_pcl_point_cloud.clear();
    const std::size_t N_detections = detection_list_msg.list_detections.size();
    out_pcl_point_cloud.reserve(N_detections);

    for (std::size_t i=0; i < N_detections; ++i)
    {
        const auto& det = detection_list_msg.list_detections[i];
        if (gating && !constants_filter(det, cfg)) continue;

        const double azimuth = det.f_azimuthangle;
        const double elevation = det.f_elevationangle;
        // unit ray in radar frame [r_x^r, r_y^r, r_z^r]
        const double r_x = static_cast <float>(std::cos(elevation) * std::cos(azimuth));
        const double r_y = static_cast <float>(std::cos(elevation) * std::sin(azimuth));
        const double r_z = static_cast <float>(std::sin(elevation));

        RadarPointCloudType point{};

        point.x = det.f_range * r_x;
        point.y = det.f_range * r_y;
        point.z = det.f_range * r_z;
        point.azimuth_angle = det.f_azimuthangle;
        point.elevation_angle = det.f_elevationangle;
        point.v_doppler_mps = det.f_rangerate;
        point.radial_dist = det.f_range;

        out_pcl_point_cloud.emplace_back(point);
    }

    out_pcl_point_cloud.height = 1;
    out_pcl_point_cloud.width = out_pcl_point_cloud.size();
    return !out_pcl_point_cloud.empty();
}

void pclToPointCloud2(const pcl::PointCloud<RadarPointCloudType>& point_cloud,
                 const std_msgs::msg::Header& header,
                 sensor_msgs::msg::PointCloud2& out_msg)
{
  pcl::PCLPointCloud2 tmp;
  pcl::toPCLPointCloud2<RadarPointCloudType>(point_cloud, tmp);
  pcl_conversions::fromPCL(tmp, out_msg);
  out_msg.header = header;
}

AlignedVector<Target> pclToTargets(const pcl::PointCloud<RadarPointCloudType>& point_cloud, const ReveConfig& cfg)
{
  AlignedVector<Target> targets;
  targets.reserve(point_cloud.size());

  for(const auto& point : point_cloud)
  {
    const double range = std::max<double>(point.radial_dist, 1e-9);

    Target t; // size = targetIndex::SIZE
    t[targetIndex::azimuth]         = point.azimuth_angle;
    t[targetIndex::elevation]       = point.elevation_angle;
    t[targetIndex::x_r]             = point.x;
    t[targetIndex::y_r]             = point.y;
    t[targetIndex::z_r]             = point.z;
    t[targetIndex::radial_distance] = range;
    t[targetIndex::r_x]             = point.x / range;
    t[targetIndex::r_y]             = point.y / range;
    t[targetIndex::r_z]             = point.z / range;
    t[targetIndex::v_doppler]       = cfg.radar_velocity_correction_factor * point.v_doppler_mps;

    targets.emplace_back(t);
  }
  return targets;
}

reve_pkg::RadarPointCloudType targetToPclPoint(const Target det) 
{
    RadarPointCloudType point{};

    point.x               = static_cast<float>(det[targetIndex::x_r]);
    point.y               = static_cast<float>(det[targetIndex::y_r]);
    point.z               = static_cast<float>(det[targetIndex::z_r]);
    point.azimuth_angle   = static_cast<float>(det[targetIndex::azimuth]);
    point.elevation_angle = static_cast<float>(det[targetIndex::elevation]);
    point.v_doppler_mps   = static_cast<float>(det[targetIndex::v_doppler]);
    point.radial_dist     = static_cast<float>(det[targetIndex::radial_distance]);

    return point;
}

Eigen::MatrixXd buildRadarData(const AlignedVector<Target>& targets)
{
  const std::size_t M =static_cast<uint16_t>(targets.size());
  Eigen::Matrix<double, Eigen::Dynamic, 4> R_d(M,4);
  for (std::size_t i=0; i < M; ++i)
  {
    const auto& t = targets[i];
    write_row(R_d, i, t[targetIndex::r_x], t[targetIndex::r_y], t[targetIndex::r_z], t[targetIndex::v_doppler]);
  }
  return R_d;
}

Eigen::MatrixXd buildRadarData(const pcl::PointCloud<RadarPointCloudType>& pcl_point_cloud)
{
  const std::size_t M = static_cast<int>(pcl_point_cloud.size());
  Eigen::Matrix<double, Eigen::Dynamic, 4> R_d(M, 4); // rx, ry, rz, vd

  for (std::size_t i = 0; i < M; ++i) {
    const auto& point = pcl_point_cloud[i];
    const double range = std::max<double>(point.radial_dist, 1e-9); // guard against div by zero
    
    write_row(R_d, i, point.x/range, point.y/range, point.z/range, point.v_doppler_mps);
  }
  return R_d;
}

} // namespace reve_pkg