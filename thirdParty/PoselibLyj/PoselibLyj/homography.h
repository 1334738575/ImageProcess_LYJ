#pragma once

#include "PoselibLyj/types.h"

#include <Eigen/Core>

#include <vector>

namespace poseliblyj {

// Four-point minimal solver. The convention is x2 = H * x1. Only the first
// four correspondences are used and homogeneous coordinates must be finite.
int homography_4pt(const std::vector<Point3D>& x1,
                   const std::vector<Point3D>& x2,
                   Eigen::Matrix3d* homography,
                   bool check_orientation = true);

// Robust homography estimation with MSAC, optional PROSAC, local normalized
// DLT refits and non-linear forward-transfer-error refinement.
RansacStats ransac_homography(const std::vector<Point2D>& x1,
                              const std::vector<Point2D>& x2,
                              const HomographyOptions& options,
                              Eigen::Matrix3d* homography,
                              std::vector<char>* inliers);

// PoseLib-compatible high-level name. Thresholds use the input coordinate
// units, so max_error is measured in pixels when pixel coordinates are used.
RansacStats estimate_homography(const std::vector<Point2D>& x1,
                                const std::vector<Point2D>& x2,
                                const HomographyOptions& options,
                                Eigen::Matrix3d* homography,
                                std::vector<char>* inliers);

} // namespace poseliblyj
