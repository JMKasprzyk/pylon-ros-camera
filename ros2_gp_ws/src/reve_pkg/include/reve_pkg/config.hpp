#pragma once
#include <Eigen/Dense>

namespace reve_pkg {

/**
 * @brief struct storing REVE config values.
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

struct ReveConfig {
    // --- filtering ---
    double min_dist                         = 0.25;   // min dist of valid detection [m]
    double max_dist                         = 100.0;  // max dist of valid detection [m]
    int    min_db                           = 5;      // min SNR [dB]
    double elevation_thresh_deg             = 60.0;   // threshold for elevation [deg]
    double azimuth_thresh_deg               = 60.0;   // threshold for azimuth [deg]
    double radar_velocity_correction_factor = 1.0;    // Doppler sign/scale correction [-]

    // --- zero velocity detection ---
    double thresh_zero_velocity       = 0.05;                 // zero velocity threshold [m/s]
    double allowed_outlier_percentage = 0.25;                 // outlier ratio (=percentage of detections which are allowed to be above thresh_zero_velocity)
    Eigen::Vector3d sigma_zero_velocity{.025, .025, .025};    // zero velocity std dev [m/s]

    // --- result filtering ---
    Eigen::Vector3d max_sigma{.2, .15, .2};     // max estimated sigma to be considered an inlier (right) [m/s]
    double max_r_cond  = 1000.0;                // max conditional number of LSQ Pseudo Inverse to ensure a stable result
    bool   use_ldlt_instead_of_bdcsvd = false;          // true == cholesky LDL^T decomp faster but less stable

    // --- RANSAC parameters ---
    bool   use_ransac      = true;
    double outlier_prob    = 0.4;     // worst-case outlier prob
    double success_prob    = 0.9999;  // probability of finding inliers
    int    N_ransac_points = 3;       // minimal sample size
    double inlier_thresh   = 0.15;    // inlier threshold [m/s]

    // --- noise offset (variance floor) ---
    Eigen::Vector3d sigma_offset_radar{.05, .025, .05}; // offset (uncertainty) added to estimated sigmas
};

} // namespace reve_pkg
