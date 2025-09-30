#pragma once
#include <rclcpp/rclcpp.hpp>
#include "reve_pkg/config.hpp"

namespace reve_pkg {

/**
 * @brief Load ReveConfig from ROS2 parameters.
 *        Field names and defaults mirror reve_pkg/config/reve_params.yaml.
 * Filtering:
 *  - min_dist  [m]
 *      Minimum valid detection range.
 *  - max_dist  [m]
 *      Maximum valid detection range.
 *  - min_db    [dB]
 *      Minimum SNR (dB) gate (use if available from sensor/message).
 *  - elevation_thresh_deg  [deg]
 *      Absolute elevation angle threshold (FOV gate).
 *  - azimuth_thresh_deg    [deg]
 *      Absolute azimuth angle threshold (FOV gate).
 *  - radar_velocity_correction_factor  [-]
 *      Doppler sign/scale correction applied to measured radial velocity.
 *
 * Zero-velocity detection:
 *  - thresh_zero_velocity  [m/s]
 *      Inlier threshold used to detect standstill (all inliers below this).
 *  - allowed_outlier_percentage  [0..1]
 *      Fraction of detections allowed to exceed thresh_zero_velocity at standstill.
 *  - sigma_zero_velocity  [m/s]
 *      Standard deviation (x,y,z) used when zero velocity is declared.
 *      ROS param keys for components: sigma_zero_velocity_x / _y / _z.
 *
 * Result filtering (solution quality checks) and linear solver choice:
 *  - max_sigma  [m/s] (default [0.2, 0.15, 0.2])
 *      Maximum acceptable estimated std dev on (v_x, v_y, v_z).
 *      ROS param keys for components: max_sigma_x / _y / _z.
 *  - max_r_cond  [-] (default 1.0e3)
 *      Maximum condition number for HᵀH; guards unstable solves.
 *  - use_ldlt_instead_of_bdcsvd  [bool]
 *      If true, use LDL^T (Cholesky variant) solve for speed; otherwise use BDC-SVD for stability.
 *
 * RANSAC (robust model estimation):
 *  - use_ransac       [bool]  
 *      Enable/disable the RANSAC wrapper around LSQ.
 *  - outlier_prob     [0..1]  
 *      Worst-case outlier probability used to size iterations (if you compute them).
 *  - success_prob     [0..1]  
 *      Desired probability of finding an all-inlier sample (for iteration sizing).
 *  - N_ransac_points  [int]  
 *      Minimal sample size (3 for v_x, v_y, v_z with a single-radar Doppler model).
 *  - inlier_thresh    [m/s] 
 *      Inlier residual threshold for consensus (|v_d - r·v̂| < inlier_thresh).
 *
 * Noise offset (variance floor):
 *  - sigma_offset_radar  [m/s]
 *      Per-axis std dev floor added to the estimated covariance diagonal post-solve.
 *      ROS param keys for components: sigma_offset_radar_x / _y / _z.
 *
 */

inline reve_pkg::ReveConfig load_reve_ros_params(rclcpp::Node& node) {
  ReveConfig config;

  auto dec_param = [&](const char* name, auto def) {
    return node.declare_parameter(name, def);
  };
  // --- filtering ---
  config.min_dist                         = dec_param("min_dist", config.min_dist);
  config.max_dist                         = dec_param("max_dist", config.max_dist);
  config.min_db                           = dec_param("min_db", config.min_db);
  config.elevation_thresh_deg             = dec_param("elevation_thresh_deg", config.elevation_thresh_deg);
  config.azimuth_thresh_deg               = dec_param("azimuth_thresh_deg", config.azimuth_thresh_deg);
  config.radar_velocity_correction_factor = dec_param("radar_velocity_correction_factor", config.radar_velocity_correction_factor);
  // --- zero velocity detection ---
  config.thresh_zero_velocity       = dec_param("thresh_zero_velocity", config.thresh_zero_velocity);
  config.allowed_outlier_percentage = dec_param("allowed_outlier_percentage", config.allowed_outlier_percentage);
  config.sigma_zero_velocity = Eigen::Vector3d(
      dec_param("sigma_zero_velocity_x", config.sigma_zero_velocity.x()),
      dec_param("sigma_zero_velocity_y", config.sigma_zero_velocity.y()),
      dec_param("sigma_zero_velocity_z", config.sigma_zero_velocity.z()));

  // --- result filtering ---
  config.max_sigma = Eigen::Vector3d(
      dec_param("max_sigma_x", config.max_sigma.x()),
      dec_param("max_sigma_y", config.max_sigma.y()),
      dec_param("max_sigma_z", config.max_sigma.z()));
  config.max_r_cond = dec_param("max_r_cond", config.max_r_cond);
  config.use_ldlt_instead_of_bdcsvd = dec_param("use_ldlt_instead_of_bdcsvd", config.use_ldlt_instead_of_bdcsvd);

  // --- RANSAC parameters ---
  config.use_ransac      = dec_param("use_ransac", config.use_ransac);
  config.outlier_prob    = dec_param("outlier_prob", config.outlier_prob);
  config.success_prob    = dec_param("success_prob", config.success_prob);
  config.N_ransac_points = dec_param("N_ransac_points", config.N_ransac_points);
  config.inlier_thresh   = dec_param("inlier_thresh", config.inlier_thresh);

  // --- noise offset (variance floor) ---
  config.sigma_offset_radar = Eigen::Vector3d(
      dec_param("sigma_offset_radar_x", config.sigma_offset_radar.x()),
      dec_param("sigma_offset_radar_y", config.sigma_offset_radar.y()),
      dec_param("sigma_offset_radar_z", config.sigma_offset_radar.z()));

  return config;
}

} // namespace reve_pkg
