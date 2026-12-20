#pragma once

#include "PoselibLyj/camera_pose.h"
#include "PoselibLyj/types.h"

#include <vector>

namespace poseliblyj {

// Camera-aware measurements for tangent-Sampson relative pose estimation.
// rays are unit bearing vectors and jacobians are d(ray)/d(pixel).
struct CameraRelativeData {
    std::vector<Point3D> rays1;
    std::vector<Point3D> rays2;
    std::vector<Eigen::Matrix<double, 3, 2>> jacobians1;
    std::vector<Eigen::Matrix<double, 3, 2>> jacobians2;
};

// Estimates x2 = R * x1 + t from normalized image coordinates using a
// calibrated five-point solver, cheirality-aware MSAC, LO and pose refinement.
RansacStats ransac_relpose(const std::vector<Point2D>& x1,
                           const std::vector<Point2D>& x2,
                           const RelativePoseOptions& opt,
                           CameraPose* best_model,
                           std::vector<char>* best_inliers);

// Camera-aware variant matching PoseLib's CameraRelativePoseEstimator.
// x1/x2 are retained for size/order validation and should be the original
// pixel coordinates corresponding to data.rays{1,2}.
RansacStats ransac_relpose_camera(const std::vector<Point2D>& x1,
                                  const std::vector<Point2D>& x2,
                                  const CameraRelativeData& data,
                                  const RelativePoseOptions& opt,
                                  CameraPose* best_model,
                                  std::vector<char>* best_inliers);

} // namespace poseliblyj
