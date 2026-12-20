// Copyright (c) 2020, Viktor Larsson
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <Eigen/Dense>
#include <vector>

namespace poseliblyj {

// Nister's calibrated five-point solver. Returns all real essential matrices.
int relpose_5pt(const std::vector<Eigen::Vector3d>& x1,
                const std::vector<Eigen::Vector3d>& x2,
                std::vector<Eigen::Matrix3d>* essential_matrices);

} // namespace poseliblyj
