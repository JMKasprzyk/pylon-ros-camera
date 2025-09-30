#ifndef PCL_NO_PRECOMPILE
#define PCL_NO_PRECOMPILE
#endif

#include <random>
#include <algorithm>

#include "reve_pkg/ego_velocity_estimator.hpp"
#include "reve_pkg/radar_point_cloud.hpp"

#include "reve_pkg/data_types.hpp"

using namespace reve_pkg;

//clang format off
POINT_CLOUD_REGISTER_POINT_STRUCT(reve_pkg::RadarPointCloudType,
    (float, x, x) (float, y, y) (float, z, z)
    (float, azimuth_angle, azimuth_angle) (float, elevation_angle, elevation_angle) 
    (float, v_doppler_mps, v_doppler_mps) (float, radial_dist, radial_dist))
//clang format on

bool RadarEgoVelocityEstimator::estimateEgoVelocity(const ars548_messages::msg::DetectionList& detection_list_msg,
                                                    reve_pkg::Vector3x1& v_r, reve_pkg::Matrix3x3& Cov_v_r,
                                                    pcl::PointCloud<reve_pkg::RadarPointCloudType>& inliers_point_cloud)
{
    auto valid_cloud = std::make_shared<pcl::PointCloud<reve_pkg::RadarPointCloudType>>();
    bool success = false;

    if(!ars548DetectionListToPcl(detection_list_msg, *valid_cloud, cfg_, true)){ // constant filtering ON
        return false; // no useable detecitons
    }

    const auto& valid_detections = reve_pkg::pclToTargets(*valid_cloud, cfg_);


    // if(ars548DetectionListToPcl(detection_list_msg, *valid_cloud, cfg_, true)) //error: gating is undefined
    // {   
    //     std::vector<reve_pkg::Target> valid_detections;
    //     for (uint j=0; j < valid_cloud->size(); ++j)
    //     {
    //         const auto target = valid_cloud->at(j);
    //         reve_pkg::Target valid_target;
    //         valid_target << target.azimuth_angle, target.elevation_angle, target.x, target.y, target.z, 
    //                         target.radial_dist, target.x/target.radial_dist, target.y/target.radial_dist, 
    //                         target.z/target.radial_dist, target.v_doppler_mps;
    //         valid_detections.emplace_back(valid_target);
    //     }
    // }

    if(valid_detections.size() < 2) return false; // error: "valid_detections" is undefined

    // Zero velocity handling
    std::vector<double> abs_vd;
    for (const auto& det : valid_detections) abs_vd.emplace_back(std::fabs(det[targetIndex::v_doppler]));
    const size_t cut_off = static_cast<std::size_t>(abs_vd.size() * (1 - cfg_.allowed_outlier_percentage));
    std::nth_element(abs_vd.begin(), abs_vd.begin() + cut_off, abs_vd.end());
    const auto quantile = abs_vd[cut_off];

    if(quantile < cfg_.thresh_zero_velocity)
    {
        // RCLCPP_WARN_STREAM_SKIPFIRST(node->get_logger(), "ZERO VELOCITY handling triggered!");
        // zero ego-velocity scenario
        v_r = reve_pkg::Vector3x1(0,0,0);
        Cov_v_r.setIdentity();
        Cov_v_r.diagonal() = cfg_.sigma_zero_velocity.array().square().matrix();

        for(const auto& det : valid_detections){
            if(std::fabs(det[targetIndex::v_doppler]) < cfg_.thresh_zero_velocity)
                inliers_point_cloud.push_back(reve_pkg::targetToPclPoint(det));
        }
        success = true;
    }
    else
    {
        // LSQ estimator
        reve_pkg::Matrix Rd_Matrix(valid_detections.size(), 4);
        // uint idx = 0;
        for(uint i = 0; i < static_cast<uint>(valid_detections.size()); ++i)
        {
            const auto& det = valid_detections[i];
            Rd_Matrix.row(i) << det[targetIndex::r_x], det[targetIndex::r_y], det[targetIndex::r_z], det[targetIndex::v_doppler];
        }
            
        
        if(cfg_.use_ransac)
        {
            std::vector<uint32_t> inliers_idx_best; // is it better to allocate memory for it?
            success = solve3DRansacLsq(Rd_Matrix, v_r, Cov_v_r, inliers_idx_best);

            inliers_point_cloud.clear();
            inliers_point_cloud.reserve(inliers_idx_best.size());
            for(auto idx : inliers_idx_best)
                inliers_point_cloud.push_back(reve_pkg::targetToPclPoint(valid_detections[idx]));
        }
        else //LSQ on all detections in radar scan
        {
            success = solve3DVelocityLsq(Rd_Matrix, v_r, Cov_v_r, true); // true := uncertainty est. ON
            if (success){
                inliers_point_cloud.clear();
                inliers_point_cloud.reserve(valid_detections.size());
                for(const auto& det : valid_detections)
                    inliers_point_cloud.push_back(targetToPclPoint(det));
            }
        }
    }
    return success;
}

bool RadarEgoVelocityEstimator::solve3DRansacLsq(const Eigen::Ref<const Eigen::Matrix<double,Eigen::Dynamic, 4>>& radar_data,
                                                 reve_pkg::Vector3x1& v_r, reve_pkg::Matrix3x3& Cov_v_r, std::vector<uint32_t>& inlier_idx_best)
{
    // R = [r_x, r_y, r_z]; d = v_d
    const auto R = radar_data.leftCols<3>();
    const auto d = radar_data.col(3);

    const std::size_t M_samples = static_cast<std::size_t>(radar_data.rows()); // # of det in pcd
    //allocate memory and create idx vector [0,1,2,...,N]
    std::vector<std::size_t> idx(M_samples); 
    for (std::size_t i=0; i < M_samples; ++i) idx[i] = i;

    std::random_device rd;
    std::mt19937 g(rd());

    if (M_samples >= static_cast<std::size_t>(cfg_.N_ransac_points))
    {
        for (std::size_t k=0; k < ransac_iter_; ++k)
        {
            std::shuffle(idx.begin(), idx.end(), g);
            Eigen::Matrix<double, Eigen::Dynamic, 4> radar_data_iter(cfg_.N_ransac_points, 4); // completely static at run time we know the dim before we run the node
            
            for(std::size_t j=0; j < static_cast<std::size_t>(cfg_.N_ransac_points); ++j) radar_data_iter.row(j) = radar_data.row(idx[j]);

            if(solve3DVelocityLsq(radar_data_iter, v_r, Cov_v_r, false)) // LSQ only on 3 rand candidate detection
            {
                const Eigen::VectorXd error = (d - R*v_r).array().abs(); // for all detections [Mx1]
                std::vector<uint> inlier_idx;
                for(uint m=0; m < error.rows(); ++m)
                {
                    if(error(m) < cfg_.inlier_thresh) inlier_idx.emplace_back(m);
                }
                if(inlier_idx.size() > inlier_idx_best.size()) inlier_idx_best = inlier_idx;
            }
        }  
    }
    if(!inlier_idx_best.empty())
    {
        Eigen::MatrixXd rada_data_inlier (inlier_idx_best.size(), 4);
        for(uint i=0; i < inlier_idx_best.size(); ++i) rada_data_inlier.row(i) = radar_data.row(inlier_idx_best[i]);

        return solve3DVelocityLsq(rada_data_inlier, v_r, Cov_v_r, true);
    }
    return false;
}

bool RadarEgoVelocityEstimator::solve3DVelocityLsq(const Eigen::Ref<const Eigen::Matrix<double,
                                                   Eigen::Dynamic, 4>>& radar_data, reve_pkg::Vector3x1& v_r,
                                                   reve_pkg::Matrix3x3& Cov_v_r, bool estimate_uncertainty)
{
    // R = [r_x, r_y, r_z]; d = v_d
    //const auto R = radar_data.leftCols<3>(); // auto=> Eigen::Block<const Eigen::MatrixXd, Eigen::Dynamic, 3>
    const auto R = radar_data.leftCols(3); // thin U/V requires dynamic matrix both for JacobiSVD and BDCSVD
    const auto d = radar_data.col(3); // auot=> Eigen::Block<const Eigen::VectorXd, Eigen::Dynamic, 1>

    const reve_pkg::Matrix3x3 RTR = R.transpose() * R; // 3-by-3 SPD

    Eigen::SelfAdjointEigenSolver<reve_pkg::Matrix3x3> eig_solver(RTR, Eigen::EigenvaluesOnly);
    if(eig_solver.info() != Eigen::Success) return false;
    const auto& eig_vals = eig_solver.eigenvalues(); // ascending order
    // kappa = sigma_max / sigma_min = lambda_max / lambda_min
    const double lambda_max = eig_vals(eig_vals.size() - 1);
    const double lambda_min = std::max(eig_vals(0), 1e-12); // clamp to prev div by zero
    double condition_number = lambda_max / lambda_min;

    if (condition_number > cfg_.max_r_cond) return false;

    if (cfg_.use_ldlt_instead_of_bdcsvd)
        v_r = (RTR).ldlt().solve(R.transpose() * d); // LDL^T decomp on RTR Fisher info
    else
        v_r = R.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(d);

    if(estimate_uncertainty)
    {
        const reve_pkg::Vector error = R * v_r - d;
        Cov_v_r = (error.transpose() * error * (RTR).inverse()) / (R.rows() - 3);
        const reve_pkg::Vector3x1 var_v_r = Cov_v_r.diagonal(); // sigma_squared_v_r = (Cov_v_r(0,0), Cov_v_r(1,1), Cov_v_r(3,3));

        //sanity check
        if ((var_v_r.array() < -1e-12).any()) return false; // fail at truly negative var
            
        //check: std thresholds
        reve_pkg::Vector3x1 sigma_v_r = var_v_r.cwiseMax(0.0).cwiseSqrt(); // == if (sigma_v_r.x() >=0.0 && sigma_v_r.y() >=0.0  && sigma_v_r.z() >=0.0 )
        if ((sigma_v_r.array() > cfg_.max_sigma.array()).any()) return false; // == (sigma_v_r(0) > cfg_.max_sigma(0) || sigma_v_r(1) > cfg_.max_sigma(1) || sigma_v_r(2) > cfg_.max_sigma(2))

        // add variance floor(per axis) 
        Cov_v_r.diagonal().array() += cfg_.sigma_offset_radar.array().square(); //Cov_v_r + var_floor = Cov_v_r + diag(sig_offset_x/_y_z^2)
    }

    return true;

}