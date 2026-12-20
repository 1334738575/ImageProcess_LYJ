#pragma once

#include <Eigen/Core>

#include <cstddef>
#include <limits>

namespace poseliblyj {

using Point2D = Eigen::Vector2d;
using Point3D = Eigen::Vector3d;

struct RansacOptions {
    std::size_t max_iterations = 100000;
    std::size_t min_iterations = 1000;
    double dyn_num_trials_mult = 3.0;
    double success_prob = 0.9999;
    unsigned long seed = 0;
    bool progressive_sampling = false;
    std::size_t max_prosac_iterations = 100000;
    bool score_initial_model = false;
};

struct RansacStats {
    std::size_t refinements = 0;
    std::size_t iterations = 0;
    std::size_t num_inliers = 0;
    double inlier_ratio = 0.0;
    double model_score = std::numeric_limits<double>::max();
};

struct BundleOptions {
    std::size_t max_iterations = 100;
    enum LossType {
        TRIVIAL,
        TRUNCATED,
        HUBER,
        CAUCHY,
        TRUNCATED_CAUCHY,
        TRUNCATED_LE_ZACH
    } loss_type = LossType::CAUCHY;
    double loss_scale = 1.0;
    double gradient_tol = 1e-12;
    double step_tol = 1e-8;
    double relative_cost_tol = 1e-10;
    double initial_lambda = 1e-3;
    double min_lambda = 1e-10;
    double max_lambda = 1e10;
    bool verbose = false;
};

struct RelativePoseOptions {
    RansacOptions ransac;
    BundleOptions bundle;
    double max_error = 1.0;
    bool tangent_sampson = false;
    bool real_focal_check = false;
};

struct HomographyOptions {
    RansacOptions ransac;
    BundleOptions bundle;
    // Maximum forward transfer error in the same units as the input points.
    double max_error = 1.0;
};

} // namespace poseliblyj
