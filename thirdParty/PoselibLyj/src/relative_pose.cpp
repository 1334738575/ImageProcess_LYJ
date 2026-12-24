#include "PoselibLyj/relative_pose.h"
#include "PoselibLyj/five_point.h"

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <vector>

namespace poseliblyj {
namespace {

constexpr std::size_t kSampleSize = 5;
constexpr std::size_t kLinearFitMinPoints = 8;
constexpr double kEpsilon = 1e-12;

template <typename T>
T clampValue(const T& value, const T& lower, const T& upper) {
    return std::max(lower, std::min(value, upper));
}

template <typename Derived>
bool hasOnlyFiniteValues(const Eigen::MatrixBase<Derived>& value) {
    for (int row = 0; row < value.rows(); ++row) {
        for (int column = 0; column < value.cols(); ++column) {
            if (!std::isfinite(value(row, column))) {
                return false;
            }
        }
    }
    return true;
}

Eigen::Vector3d homogeneousPoint(const Point2D& point) {
    return Eigen::Vector3d(point.x(), point.y(), 1.0);
}

Eigen::Matrix3d skew(const Eigen::Vector3d& value) {
    Eigen::Matrix3d result;
    result << 0.0, -value.z(), value.y(),
              value.z(), 0.0, -value.x(),
              -value.y(), value.x(), 0.0;
    return result;
}

bool normalizationTransform(const std::vector<Point2D>& points,
                            const std::vector<std::size_t>& indices,
                            Eigen::Matrix3d* transform) {
    Eigen::Vector2d center = Eigen::Vector2d::Zero();
    for (const std::size_t index : indices) {
        center += points[index];
    }
    center /= static_cast<double>(indices.size());

    double mean_distance = 0.0;
    for (const std::size_t index : indices) {
        mean_distance += (points[index] - center).norm();
    }
    mean_distance /= static_cast<double>(indices.size());
    if (!std::isfinite(mean_distance) || mean_distance < kEpsilon) {
        return false;
    }

    const double scale = std::sqrt(2.0) / mean_distance;
    *transform << scale, 0.0, -scale * center.x(),
                  0.0, scale, -scale * center.y(),
                  0.0, 0.0, 1.0;
    return true;
}

bool fitEssential(const std::vector<Point2D>& x1,
                  const std::vector<Point2D>& x2,
                  const std::vector<std::size_t>& indices,
                  Eigen::Matrix3d* essential) {
    if (indices.size() < kLinearFitMinPoints) {
        return false;
    }

    Eigen::Matrix3d transform1;
    Eigen::Matrix3d transform2;
    if (!normalizationTransform(x1, indices, &transform1) ||
        !normalizationTransform(x2, indices, &transform2)) {
        return false;
    }

    Eigen::MatrixXd constraints(indices.size(), 9);
    for (std::size_t row = 0; row < indices.size(); ++row) {
        const std::size_t index = indices[row];
        const Eigen::Vector3d point1 = transform1 * homogeneousPoint(x1[index]);
        const Eigen::Vector3d point2 = transform2 * homogeneousPoint(x2[index]);
        constraints.row(static_cast<int>(row)) <<
            point2.x() * point1.x(), point2.x() * point1.y(), point2.x(),
            point2.y() * point1.x(), point2.y() * point1.y(), point2.y(),
            point1.x(), point1.y(), 1.0;
    }

    const Eigen::JacobiSVD<Eigen::MatrixXd> constraint_svd(constraints, Eigen::ComputeFullV);
    if (constraint_svd.matrixV().cols() != 9) {
        return false;
    }
    const Eigen::VectorXd solution = constraint_svd.matrixV().col(8);
    Eigen::Matrix3d normalized_essential;
    normalized_essential << solution(0), solution(1), solution(2),
                            solution(3), solution(4), solution(5),
                            solution(6), solution(7), solution(8);
    Eigen::Matrix3d candidate = transform2.transpose() * normalized_essential * transform1;

    Eigen::JacobiSVD<Eigen::Matrix3d> essential_svd(candidate, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d U = essential_svd.matrixU();
    Eigen::Matrix3d V = essential_svd.matrixV();
    if (U.determinant() < 0.0) {
        U.col(2) *= -1.0;
    }
    if (V.determinant() < 0.0) {
        V.col(2) *= -1.0;
    }
    const Eigen::Vector3d singular_values = essential_svd.singularValues();
    const double value = 0.5 * (singular_values(0) + singular_values(1));
    if (!std::isfinite(value) || value < kEpsilon) {
        return false;
    }
    *essential = U * Eigen::Vector3d(value, value, 0.0).asDiagonal() * V.transpose();
    essential->normalize();
    return hasOnlyFiniteValues(*essential);
}

double sampsonError(const Eigen::Matrix3d& essential,
                    const Point2D& point1,
                    const Point2D& point2) {
    const Eigen::Vector3d homogeneous1 = homogeneousPoint(point1);
    const Eigen::Vector3d homogeneous2 = homogeneousPoint(point2);
    const Eigen::Vector3d line2 = essential * homogeneous1;
    const Eigen::Vector3d line1 = essential.transpose() * homogeneous2;
    const double residual = homogeneous2.dot(line2);
    const double denominator = line1.head<2>().squaredNorm() + line2.head<2>().squaredNorm();
    if (!std::isfinite(denominator) || denominator < kEpsilon) {
        return std::numeric_limits<double>::infinity();
    }
    return residual * residual / denominator;
}

struct Score {
    std::size_t inlier_count = 0;
    double cost = std::numeric_limits<double>::max();
};

Score scoreEssential(const Eigen::Matrix3d& essential,
                     const std::vector<Point2D>& x1,
                     const std::vector<Point2D>& x2,
                     double squared_threshold,
                     std::vector<char>* inliers) {
    Score score;
    score.cost = 0.0;
    if (inliers != nullptr) {
        inliers->assign(x1.size(), 0);
    }
    for (std::size_t index = 0; index < x1.size(); ++index) {
        const double error = sampsonError(essential, x1[index], x2[index]);
        const bool is_inlier = error < squared_threshold;
        score.inlier_count += is_inlier ? 1U : 0U;
        score.cost += is_inlier ? error : squared_threshold;
        if (inliers != nullptr && is_inlier) {
            (*inliers)[index] = 1;
        }
    }
    return score;
}

bool hasPositiveDepth(const CameraPose& pose,
                      const Point2D& point1,
                      const Point2D& point2,
                      double min_depth = 0.01) {
    const Eigen::Vector3d ray1 = homogeneousPoint(point1).normalized();
    const Eigen::Vector3d ray2 = homogeneousPoint(point2).normalized();
    const Eigen::Vector3d rotated_ray1 = pose.R() * ray1;
    const double a = -rotated_ray1.dot(ray2);
    const double b1 = -rotated_ray1.dot(pose.t);
    const double b2 = ray2.dot(pose.t);
    const double lambda1 = b1 - a * b2;
    const double lambda2 = -a * b1 + b2;
    const double scaled_min_depth = min_depth * std::max(0.0, 1.0 - a * a);
    return lambda1 > scaled_min_depth && lambda2 > scaled_min_depth;
}

bool checkCheirality(const CameraPose& pose, const Eigen::Vector3d& x1,
                    const Eigen::Vector3d& x2, double min_depth = 0.0) {
    const Eigen::Vector3d Rx1 = pose.R() * x1;
    const double a = -Rx1.dot(x2);
    const double b1 = -Rx1.dot(pose.t);
    const double b2 = x2.dot(pose.t);
    const double lambda1 = b1 - a * b2;
    const double lambda2 = -a * b1 + b2;
    min_depth *= (1.0 - a * a);
    return lambda1 > min_depth && lambda2 > min_depth;
}

void motionFromEssential(const Eigen::Matrix3d& E,
                         const std::vector<Eigen::Vector3d>& x1,
                         const std::vector<Eigen::Vector3d>& x2,
                         std::vector<CameraPose>* poses) {
    if (poses == nullptr) return;
    Eigen::Vector3d u12 = E.col(0).cross(E.col(1));
    Eigen::Vector3d u13 = E.col(0).cross(E.col(2));
    Eigen::Vector3d u23 = E.col(1).cross(E.col(2));
    const double n12 = u12.squaredNorm(), n13 = u13.squaredNorm(), n23 = u23.squaredNorm();
    if (std::max(n12, std::max(n13, n23)) < kEpsilon) return;
    Eigen::Matrix3d UW, Vt;
    if (n12 > n13) {
        UW.col(1) = (n12 > n23 ? E.col(0) : E.col(1)).normalized();
        UW.col(2) = (n12 > n23 ? u12 : u23).normalized();
    } else {
        UW.col(1) = (n13 > n23 ? E.col(0) : E.col(1)).normalized();
        UW.col(2) = (n13 > n23 ? u13 : u23).normalized();
    }
    UW.col(0) = -UW.col(2).cross(UW.col(1));
    Vt.row(0) = UW.col(1).transpose() * E;
    Vt.row(1) = -UW.col(0).transpose() * E;
    Vt.row(0).normalize();
    Vt.row(1) -= Vt.row(0).dot(Vt.row(1)) * Vt.row(0);
    Vt.row(1).normalize();
    Vt.row(2) = Vt.row(0).cross(Vt.row(1));

    const auto valid = [&](const CameraPose& p) {
        for (std::size_t i = 0; i < x1.size(); ++i)
            if (!checkCheirality(p, x1[i], x2[i])) return false;
        return true;
    };
    const Eigen::Matrix3d rotation0 = UW * Vt;
    const Eigen::Vector3d translation0 = UW.col(2);
    CameraPose pose(rotation0, translation0);
    if (valid(pose)) poses->push_back(pose);
    pose.t = -pose.t;
    if (valid(pose)) poses->push_back(pose);
    UW.block<3, 2>(0, 0) = -UW.block<3, 2>(0, 0);
    pose = CameraPose(Eigen::Matrix3d(UW * Vt), Eigen::Vector3d(UW.col(2)));
    if (valid(pose)) poses->push_back(pose);
    pose.t = -pose.t;
    if (valid(pose)) poses->push_back(pose);
}

Score scorePose(const CameraPose& pose,
                const std::vector<Point2D>& x1,
                const std::vector<Point2D>& x2,
                double squared_threshold,
                std::vector<char>* inliers) {
    const Eigen::Matrix3d essential = skew(pose.t.normalized()) * pose.R();
    Score score;
    score.cost = 0.0;
    if (inliers != nullptr) {
        inliers->assign(x1.size(), 0);
    }
    for (std::size_t index = 0; index < x1.size(); ++index) {
        const double error = sampsonError(essential, x1[index], x2[index]);
        const bool is_inlier = error < squared_threshold &&
            checkCheirality(pose, homogeneousPoint(x1[index]).normalized(),
                            homogeneousPoint(x2[index]).normalized(), 0.01);
        score.inlier_count += is_inlier ? 1U : 0U;
        score.cost += is_inlier ? error : squared_threshold;
        if (inliers != nullptr && is_inlier) {
            (*inliers)[index] = 1;
        }
    }
    return score;
}

double tangentSampsonError(const Eigen::Matrix3d& essential,
                           const Point3D& ray1,
                           const Point3D& ray2,
                           const Eigen::Matrix<double, 3, 2>& jacobian1,
                           const Eigen::Matrix<double, 3, 2>& jacobian2) {
    const double constraint = ray2.dot(essential * ray1);
    const Eigen::Vector2d tangent2 = jacobian2.transpose() * essential * ray1;
    const Eigen::Vector2d tangent1 = jacobian1.transpose() * essential.transpose() * ray2;
    const double denominator = tangent1.squaredNorm() + tangent2.squaredNorm();
    if (!std::isfinite(constraint) || !std::isfinite(denominator) || denominator < kEpsilon) {
        return std::numeric_limits<double>::infinity();
    }
    return constraint * constraint / denominator;
}

Score scorePoseCamera(const CameraPose& pose,
                      const CameraRelativeData& data,
                      double squared_threshold,
                      std::vector<char>* inliers) {
    Score score;
    score.cost = 0.0;
    const std::size_t count = data.rays1.size();
    if (inliers != nullptr) {
        inliers->assign(count, 0);
    }
    if (data.rays2.size() != count || data.jacobians1.size() != count ||
        data.jacobians2.size() != count) {
        score.cost = std::numeric_limits<double>::max();
        return score;
    }
    const Eigen::Matrix3d essential = skew(pose.t.normalized()) * pose.R();
    for (std::size_t index = 0; index < count; ++index) {
        const double error = tangentSampsonError(
            essential, data.rays1[index], data.rays2[index],
            data.jacobians1[index], data.jacobians2[index]);
        const bool is_inlier = error < squared_threshold &&
            checkCheirality(pose, data.rays1[index], data.rays2[index], 0.01);
        score.inlier_count += is_inlier ? 1U : 0U;
        score.cost += is_inlier ? error : squared_threshold;
        if (inliers != nullptr && is_inlier) {
            (*inliers)[index] = 1;
        }
    }
    return score;
}

bool betterScore(const Score& candidate, const Score& current) {
    const double tolerance = 1e-12 * std::max(1.0, std::abs(current.cost));
    return candidate.cost + tolerance < current.cost ||
           (std::abs(candidate.cost - current.cost) <= tolerance &&
            candidate.inlier_count > current.inlier_count);
}

bool equivalentScore(const Score& candidate, const Score& current) {
    const double tolerance = 1e-12 * std::max(1.0, std::abs(current.cost));
    return std::abs(candidate.cost - current.cost) <= tolerance &&
           candidate.inlier_count == current.inlier_count;
}

std::vector<std::size_t> inlierIndices(const std::vector<char>& inliers) {
    std::vector<std::size_t> result;
    result.reserve(inliers.size());
    for (std::size_t index = 0; index < inliers.size(); ++index) {
        if (inliers[index]) {
            result.push_back(index);
        }
    }
    return result;
}

std::size_t dynamicIterationLimit(std::size_t inlier_count,
                                  std::size_t point_count,
                                  const RansacOptions& options) {
    if (inlier_count < kSampleSize || point_count == 0) {
        return options.max_iterations;
    }
    double good_sample_probability = 1.0;
    for (std::size_t index = 0; index < kSampleSize; ++index) {
        good_sample_probability *= static_cast<double>(inlier_count - index) /
                                   static_cast<double>(point_count - index);
    }
    if (good_sample_probability >= 1.0 - kEpsilon) {
        return options.min_iterations;
    }
    if (good_sample_probability <= kEpsilon) {
        return options.max_iterations;
    }
    const double success_probability = clampValue(options.success_prob, kEpsilon, 1.0 - kEpsilon);
    const double trials = std::log1p(-success_probability) / std::log1p(-good_sample_probability);
    const double multiplier = std::max(1.0, options.dyn_num_trials_mult);
    const double requested = std::ceil(trials * multiplier);
    const std::size_t bounded = requested >= static_cast<double>(options.max_iterations)
        ? options.max_iterations
        : static_cast<std::size_t>(requested);
    return clampValue(bounded, options.min_iterations, options.max_iterations);
}

std::vector<std::size_t> makeProsacGrowth(std::size_t point_count,
                                          std::size_t max_iterations) {
    std::vector<std::size_t> growth(std::max(point_count, kSampleSize), 1);
    if (point_count <= kSampleSize || max_iterations == 0) {
        return growth;
    }
    double expected_samples = static_cast<double>(max_iterations);
    for (std::size_t index = 0; index < kSampleSize; ++index) {
        expected_samples *= static_cast<double>(kSampleSize - index) /
                            static_cast<double>(point_count - index);
    }
    std::size_t cumulative_growth = 1;
    for (std::size_t subset = kSampleSize; subset < point_count; ++subset) {
        const double next_expected = expected_samples *
            static_cast<double>(subset + 1) /
            static_cast<double>(subset + 1 - kSampleSize);
        cumulative_growth += static_cast<std::size_t>(std::ceil(next_expected - expected_samples));
        growth[subset] = cumulative_growth;
        expected_samples = next_expected;
    }
    return growth;
}

void drawSample(std::mt19937_64* generator,
                std::size_t point_count,
                std::size_t iteration,
                const RansacOptions& options,
                const std::vector<std::size_t>& prosac_growth,
                std::size_t* prosac_subset_size,
                std::array<std::size_t, kSampleSize>* sample) {
    std::size_t subset_size = point_count;
    bool force_newest = false;
    if (options.progressive_sampling && options.max_prosac_iterations > 0 &&
        iteration < options.max_prosac_iterations && point_count > kSampleSize) {
        subset_size = *prosac_subset_size;
        force_newest = true;
    }

    const std::size_t random_count = force_newest ? kSampleSize - 1 : kSampleSize;
    const std::size_t random_upper = force_newest ? subset_size - 2 : subset_size - 1;
    std::uniform_int_distribution<std::size_t> distribution(0, random_upper);
    for (std::size_t sample_index = 0; sample_index < random_count; ++sample_index) {
        std::size_t candidate = 0;
        do {
            candidate = distribution(*generator);
        } while (std::find(sample->begin(), sample->begin() + sample_index, candidate) !=
                 sample->begin() + sample_index);
        (*sample)[sample_index] = candidate;
    }
    if (force_newest) {
        (*sample)[kSampleSize - 1] = subset_size - 1;
        const std::size_t next_sample_number = iteration + 2;
        if (next_sample_number < options.max_prosac_iterations &&
            next_sample_number > prosac_growth[subset_size - 1] &&
            *prosac_subset_size < point_count) {
            ++(*prosac_subset_size);
        }
    }
}

bool triangulatesInFront(const Point2D& point1,
                         const Point2D& point2,
                         const Eigen::Matrix3d& rotation,
                         const Eigen::Vector3d& translation) {
    Eigen::Matrix<double, 4, 4> equations;
    equations.row(0) << -1.0, 0.0, point1.x(), 0.0;
    equations.row(1) << 0.0, -1.0, point1.y(), 0.0;
    Eigen::Matrix<double, 3, 4> projection;
    projection.block<3, 3>(0, 0) = rotation;
    projection.col(3) = translation;
    equations.row(2) = point2.x() * projection.row(2) - projection.row(0);
    equations.row(3) = point2.y() * projection.row(2) - projection.row(1);

    const Eigen::Vector4d homogeneous =
        equations.jacobiSvd(Eigen::ComputeFullV).matrixV().col(3);
    if (!hasOnlyFiniteValues(homogeneous) || std::abs(homogeneous.w()) < kEpsilon) {
        return false;
    }
    const Eigen::Vector3d point = homogeneous.head<3>() / homogeneous.w();
    return point.z() > kEpsilon && (rotation * point + translation).z() > kEpsilon;
}

bool recoverPose(const Eigen::Matrix3d& essential,
                 const std::vector<Point2D>& x1,
                 const std::vector<Point2D>& x2,
                 const std::vector<char>& inliers,
                 CameraPose* pose) {
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(essential, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d U = svd.matrixU();
    Eigen::Matrix3d V = svd.matrixV();
    if (U.determinant() < 0.0) {
        U.col(2) *= -1.0;
    }
    if (V.determinant() < 0.0) {
        V.col(2) *= -1.0;
    }

    Eigen::Matrix3d W;
    W << 0.0, -1.0, 0.0,
         1.0, 0.0, 0.0,
         0.0, 0.0, 1.0;
    const std::array<Eigen::Matrix3d, 2> rotations = {
        U * W * V.transpose(), U * W.transpose() * V.transpose()};
    const Eigen::Vector3d translation = U.col(2).normalized();

    std::size_t best_positive_count = 0;
    bool found = false;
    Eigen::Matrix3d best_rotation = Eigen::Matrix3d::Identity();
    Eigen::Vector3d best_translation = Eigen::Vector3d::Zero();
    for (Eigen::Matrix3d rotation : rotations) {
        if (rotation.determinant() < 0.0) {
            rotation *= -1.0;
        }
        for (const double sign : {1.0, -1.0}) {
            const Eigen::Vector3d candidate_translation = sign * translation;
            std::size_t positive_count = 0;
            std::size_t checked = 0;
            for (std::size_t index = 0; index < inliers.size() && checked < 256; ++index) {
                if (!inliers[index]) {
                    continue;
                }
                ++checked;
                if (triangulatesInFront(x1[index], x2[index], rotation, candidate_translation)) {
                    ++positive_count;
                }
            }
            if (!found || positive_count > best_positive_count) {
                found = true;
                best_positive_count = positive_count;
                best_rotation = rotation;
                best_translation = candidate_translation;
            }
        }
    }
    if (!found || best_positive_count == 0) {
        return false;
    }
    *pose = CameraPose(best_rotation, best_translation);
    return true;
}

struct RelativePoseState {
    Eigen::Matrix3d rotation;
    Eigen::Vector3d translation;
};

Eigen::Matrix3d rotationExp(const Eigen::Vector3d& tangent) {
    const double angle = tangent.norm();
    const Eigen::Matrix3d tangent_skew = skew(tangent);
    if (angle < 1e-8) {
        return Eigen::Matrix3d::Identity() + tangent_skew + 0.5 * tangent_skew * tangent_skew;
    }
    const double inverse_angle = 1.0 / angle;
    const Eigen::Matrix3d axis_skew = tangent_skew * inverse_angle;
    return Eigen::Matrix3d::Identity() + std::sin(angle) * axis_skew +
           (1.0 - std::cos(angle)) * axis_skew * axis_skew;
}

Eigen::Matrix<double, 3, 2> translationTangentBasis(const Eigen::Vector3d& translation) {
    Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
    if (std::abs(translation.y()) < std::abs(translation.x()) &&
        std::abs(translation.y()) <= std::abs(translation.z())) {
        axis = Eigen::Vector3d::UnitY();
    } else if (std::abs(translation.z()) < std::abs(translation.x()) &&
               std::abs(translation.z()) < std::abs(translation.y())) {
        axis = Eigen::Vector3d::UnitZ();
    }

    Eigen::Matrix<double, 3, 2> basis;
    basis.col(0) = (axis - translation.dot(axis) * translation).normalized();
    basis.col(1) = translation.cross(basis.col(0)).normalized();
    return basis;
}

RelativePoseState applyIncrement(const RelativePoseState& state,
                                 const Eigen::Matrix<double, 5, 1>& increment) {
    RelativePoseState result;
    result.rotation = state.rotation * rotationExp(increment.head<3>());

    const Eigen::Vector2d translation_increment = increment.tail<2>();
    const double angle = translation_increment.norm();
    const Eigen::Vector3d tangent = translationTangentBasis(state.translation) * translation_increment;
    if (angle < 1e-8) {
        result.translation = (state.translation + tangent).normalized();
    } else {
        result.translation = std::cos(angle) * state.translation +
                             (std::sin(angle) / angle) * tangent;
        result.translation.normalize();
    }
    return result;
}

double signedSampsonResidual(const RelativePoseState& state,
                             const Point2D& point1,
                             const Point2D& point2) {
    const Eigen::Matrix3d essential = skew(state.translation) * state.rotation;
    const Eigen::Vector3d homogeneous1 = homogeneousPoint(point1);
    const Eigen::Vector3d homogeneous2 = homogeneousPoint(point2);
    const Eigen::Vector3d line2 = essential * homogeneous1;
    const Eigen::Vector3d line1 = essential.transpose() * homogeneous2;
    const double denominator = line1.head<2>().squaredNorm() + line2.head<2>().squaredNorm();
    if (!std::isfinite(denominator) || denominator < kEpsilon) {
        return 0.0;
    }
    return homogeneous2.dot(line2) / std::sqrt(denominator);
}

bool sampsonResidualAndJacobian(const RelativePoseState& state,
                                const Point2D& point1,
                                const Point2D& point2,
                                double* residual,
                                Eigen::Matrix<double, 5, 1>* jacobian) {
    const Eigen::Matrix3d essential = skew(state.translation) * state.rotation;
    const Eigen::Vector3d homogeneous1 = homogeneousPoint(point1);
    const Eigen::Vector3d homogeneous2 = homogeneousPoint(point2);
    const Eigen::Vector3d line2 = essential * homogeneous1;
    const Eigen::Vector3d line1 = essential.transpose() * homogeneous2;
    const double constraint = homogeneous2.dot(line2);
    const double denominator = line1.head<2>().squaredNorm() + line2.head<2>().squaredNorm();
    if (!std::isfinite(denominator) || denominator < kEpsilon) {
        return false;
    }

    const double inverse_norm = 1.0 / std::sqrt(denominator);
    *residual = constraint * inverse_norm;

    Eigen::Vector4d image_jacobian;
    image_jacobian << line1.x(), line1.y(), line2.x(), line2.y();
    Eigen::Matrix<double, 1, 9> essential_jacobian;
    essential_jacobian << point1.x() * point2.x(), point1.x() * point2.y(), point1.x(),
                          point1.y() * point2.x(), point1.y() * point2.y(), point1.y(),
                          point2.x(), point2.y(), 1.0;
    const double scale = constraint / denominator;
    essential_jacobian(0) -= scale *
        (image_jacobian(2) * point1.x() + image_jacobian(0) * point2.x());
    essential_jacobian(1) -= scale *
        (image_jacobian(3) * point1.x() + image_jacobian(0) * point2.y());
    essential_jacobian(2) -= scale * image_jacobian(0);
    essential_jacobian(3) -= scale *
        (image_jacobian(2) * point1.y() + image_jacobian(1) * point2.x());
    essential_jacobian(4) -= scale *
        (image_jacobian(3) * point1.y() + image_jacobian(1) * point2.y());
    essential_jacobian(5) -= scale * image_jacobian(1);
    essential_jacobian(6) -= scale * image_jacobian(2);
    essential_jacobian(7) -= scale * image_jacobian(3);
    essential_jacobian *= inverse_norm;

    Eigen::Matrix<double, 9, 3> rotation_jacobian;
    rotation_jacobian.block<3, 1>(0, 0).setZero();
    rotation_jacobian.block<3, 1>(0, 1) = -essential.col(2);
    rotation_jacobian.block<3, 1>(0, 2) = essential.col(1);
    rotation_jacobian.block<3, 1>(3, 0) = essential.col(2);
    rotation_jacobian.block<3, 1>(3, 1).setZero();
    rotation_jacobian.block<3, 1>(3, 2) = -essential.col(0);
    rotation_jacobian.block<3, 1>(6, 0) = -essential.col(1);
    rotation_jacobian.block<3, 1>(6, 1) = essential.col(0);
    rotation_jacobian.block<3, 1>(6, 2).setZero();

    const Eigen::Matrix<double, 3, 2> tangent_basis =
        translationTangentBasis(state.translation);
    Eigen::Matrix<double, 9, 2> translation_jacobian;
    for (int column = 0; column < 3; ++column) {
        translation_jacobian.block<3, 1>(3 * column, 0) =
            tangent_basis.col(0).cross(state.rotation.col(column));
        translation_jacobian.block<3, 1>(3 * column, 1) =
            tangent_basis.col(1).cross(state.rotation.col(column));
    }

    jacobian->head<3>() = (essential_jacobian * rotation_jacobian).transpose();
    jacobian->tail<2>() = (essential_jacobian * translation_jacobian).transpose();
    return hasOnlyFiniteValues(*jacobian) && std::isfinite(*residual);
}

double robustWeight(double residual, const BundleOptions& options) {
    const double scale = std::max(options.loss_scale, kEpsilon);
    const double absolute_residual = std::abs(residual);
    const double normalized_squared = residual * residual / (scale * scale);
    switch (options.loss_type) {
    case BundleOptions::TRIVIAL:
        return 1.0;
    case BundleOptions::TRUNCATED:
    case BundleOptions::TRUNCATED_LE_ZACH:
        return absolute_residual <= scale ? 1.0 : 0.0;
    case BundleOptions::HUBER:
        return absolute_residual <= scale ? 1.0 : scale / absolute_residual;
    case BundleOptions::TRUNCATED_CAUCHY:
        return absolute_residual <= scale ? 1.0 / (1.0 + normalized_squared) : 0.0;
    case BundleOptions::CAUCHY:
    default:
        return 1.0 / (1.0 + normalized_squared);
    }
}

double robustCost(double residual, const BundleOptions& options) {
    const double scale = std::max(options.loss_scale, kEpsilon);
    const double absolute_residual = std::abs(residual);
    const double squared = residual * residual;
    switch (options.loss_type) {
    case BundleOptions::TRIVIAL:
        return 0.5 * squared;
    case BundleOptions::TRUNCATED:
    case BundleOptions::TRUNCATED_LE_ZACH:
        return 0.5 * std::min(squared, scale * scale);
    case BundleOptions::HUBER:
        return absolute_residual <= scale
            ? 0.5 * squared
            : scale * (absolute_residual - 0.5 * scale);
    case BundleOptions::TRUNCATED_CAUCHY:
        return 0.5 * scale * scale *
               std::log1p(std::min(squared / (scale * scale), 1.0));
    case BundleOptions::CAUCHY:
    default:
        return 0.5 * scale * scale * std::log1p(squared / (scale * scale));
    }
}

double relativePoseCost(const RelativePoseState& state,
                        const std::vector<Point2D>& x1,
                        const std::vector<Point2D>& x2,
                        const std::vector<std::size_t>& indices,
                        const BundleOptions& options) {
    double cost = 0.0;
    for (std::size_t position = 0; position < indices.size(); ++position) {
        const std::size_t index = indices[position];
        cost += robustCost(signedSampsonResidual(state, x1[index], x2[index]), options);
    }
    return cost;
}

bool refineRelativePose(const std::vector<Point2D>& x1,
                        const std::vector<Point2D>& x2,
                        const std::vector<char>& inliers,
                        const BundleOptions& options,
                        CameraPose* pose) {
    const std::vector<std::size_t> indices = inlierIndices(inliers);
    if (pose == nullptr || indices.size() < kSampleSize || options.max_iterations == 0 ||
        pose->t.norm() < kEpsilon) {
        return false;
    }

    RelativePoseState state;
    state.rotation = pose->R();
    state.translation = pose->t.normalized();
    double cost = relativePoseCost(state, x1, x2, indices, options);
    double lambda = clampValue(options.initial_lambda, options.min_lambda, options.max_lambda);
    bool accepted_step = false;
    for (std::size_t iteration = 0; iteration < options.max_iterations; ++iteration) {
        Eigen::Matrix<double, 5, 5> hessian = Eigen::Matrix<double, 5, 5>::Zero();
        Eigen::Matrix<double, 5, 1> gradient = Eigen::Matrix<double, 5, 1>::Zero();
        for (std::size_t position = 0; position < indices.size(); ++position) {
            const std::size_t index = indices[position];
            double residual = 0.0;
            Eigen::Matrix<double, 5, 1> jacobian;
            if (!sampsonResidualAndJacobian(state, x1[index], x2[index], &residual, &jacobian)) {
                continue;
            }
            const double weight = robustWeight(residual, options);
            hessian.noalias() += weight * jacobian * jacobian.transpose();
            gradient.noalias() += weight * jacobian * residual;
        }

        if (!hasOnlyFiniteValues(hessian) || !hasOnlyFiniteValues(gradient) ||
            gradient.lpNorm<Eigen::Infinity>() <= options.gradient_tol) {
            break;
        }
        Eigen::Matrix<double, 5, 5> damped_hessian = hessian;
        for (int diagonal = 0; diagonal < 5; ++diagonal) {
            damped_hessian(diagonal, diagonal) +=
                lambda * std::max(1.0, hessian(diagonal, diagonal));
        }
        const Eigen::Matrix<double, 5, 1> step = damped_hessian.ldlt().solve(-gradient);
        if (!hasOnlyFiniteValues(step)) {
            lambda = std::min(options.max_lambda, lambda * 10.0);
            continue;
        }
        if (step.norm() <= options.step_tol) {
            break;
        }

        const RelativePoseState candidate = applyIncrement(state, step);
        const double candidate_cost = relativePoseCost(candidate, x1, x2, indices, options);
        if (std::isfinite(candidate_cost) && candidate_cost < cost) {
            const double relative_improvement =
                (cost - candidate_cost) / std::max(1.0, std::abs(cost));
            state = candidate;
            cost = candidate_cost;
            accepted_step = true;
            lambda = std::max(options.min_lambda, lambda * 0.3);
            if (relative_improvement <= options.relative_cost_tol) {
                break;
            }
        } else {
            lambda = std::min(options.max_lambda, lambda * 10.0);
            if (lambda >= options.max_lambda) {
                break;
            }
        }
    }

    if (accepted_step) {
        *pose = CameraPose(state.rotation, state.translation);
    }
    return accepted_step;
}

double signedTangentResidual(const RelativePoseState& state,
                             const CameraRelativeData& data,
                             std::size_t index) {
    const Eigen::Matrix3d essential = skew(state.translation) * state.rotation;
    const double error = tangentSampsonError(
        essential, data.rays1[index], data.rays2[index],
        data.jacobians1[index], data.jacobians2[index]);
    if (!std::isfinite(error)) {
        return 0.0;
    }
    const double constraint = data.rays2[index].dot(essential * data.rays1[index]);
    const Eigen::Vector2d tangent2 = data.jacobians2[index].transpose() * essential * data.rays1[index];
    const Eigen::Vector2d tangent1 = data.jacobians1[index].transpose() * essential.transpose() * data.rays2[index];
    const double denominator = tangent1.squaredNorm() + tangent2.squaredNorm();
    return std::isfinite(denominator) && denominator >= kEpsilon
        ? constraint / std::sqrt(denominator) : 0.0;
}

bool refineRelativePoseCamera(const CameraRelativeData& data,
                              const std::vector<char>& inliers,
                              const BundleOptions& options,
                              CameraPose* pose) {
    const std::vector<std::size_t> indices = inlierIndices(inliers);
    if (pose == nullptr || data.rays1.size() != data.rays2.size() ||
        data.jacobians1.size() != data.rays1.size() ||
        data.jacobians2.size() != data.rays1.size() || indices.size() < kSampleSize ||
        options.max_iterations == 0 || pose->t.norm() < kEpsilon) {
        return false;
    }

    RelativePoseState state;
    state.rotation = pose->R();
    state.translation = pose->t.normalized();
    auto cost = [&](const RelativePoseState& candidate) {
        double value = 0.0;
        for (const std::size_t index : indices) {
            value += robustCost(signedTangentResidual(candidate, data, index), options);
        }
        return value;
    };

    double current_cost = cost(state);
    double lambda = clampValue(options.initial_lambda, options.min_lambda, options.max_lambda);
    bool accepted_step = false;
    for (std::size_t iteration = 0; iteration < options.max_iterations; ++iteration) {
        Eigen::Matrix<double, 5, 5> hessian = Eigen::Matrix<double, 5, 5>::Zero();
        Eigen::Matrix<double, 5, 1> gradient = Eigen::Matrix<double, 5, 1>::Zero();
        for (const std::size_t index : indices) {
            const double residual = signedTangentResidual(state, data, index);
            Eigen::Matrix<double, 5, 1> jacobian;
            const double step_size = 1e-6;
            for (int parameter = 0; parameter < 5; ++parameter) {
                Eigen::Matrix<double, 5, 1> delta = Eigen::Matrix<double, 5, 1>::Zero();
                delta(parameter) = step_size;
                const RelativePoseState plus = applyIncrement(state, delta);
                delta(parameter) = -step_size;
                const RelativePoseState minus = applyIncrement(state, delta);
                jacobian(parameter) = (signedTangentResidual(plus, data, index) -
                                       signedTangentResidual(minus, data, index)) /
                                      (2.0 * step_size);
            }
            if (!std::isfinite(residual) || !hasOnlyFiniteValues(jacobian)) {
                continue;
            }
            const double weight = robustWeight(residual, options);
            hessian.noalias() += weight * jacobian * jacobian.transpose();
            gradient.noalias() += weight * jacobian * residual;
        }
        if (!hasOnlyFiniteValues(hessian) || !hasOnlyFiniteValues(gradient) ||
            gradient.lpNorm<Eigen::Infinity>() <= options.gradient_tol) {
            break;
        }
        Eigen::Matrix<double, 5, 5> damped_hessian = hessian;
        for (int diagonal = 0; diagonal < 5; ++diagonal) {
            damped_hessian(diagonal, diagonal) += lambda * std::max(1.0, hessian(diagonal, diagonal));
        }
        const Eigen::Matrix<double, 5, 1> step = damped_hessian.ldlt().solve(-gradient);
        if (!hasOnlyFiniteValues(step)) {
            lambda = std::min(options.max_lambda, lambda * 10.0);
            continue;
        }
        if (step.norm() <= options.step_tol) {
            break;
        }
        const RelativePoseState candidate = applyIncrement(state, step);
        const double candidate_cost = cost(candidate);
        if (std::isfinite(candidate_cost) && candidate_cost < current_cost) {
            const double relative_improvement = (current_cost - candidate_cost) /
                std::max(1.0, std::abs(current_cost));
            state = candidate;
            current_cost = candidate_cost;
            accepted_step = true;
            lambda = std::max(options.min_lambda, lambda * 0.3);
            if (relative_improvement <= options.relative_cost_tol) {
                break;
            }
        } else {
            lambda = std::min(options.max_lambda, lambda * 10.0);
            if (lambda >= options.max_lambda) {
                break;
            }
        }
    }
    if (accepted_step) {
        *pose = CameraPose(state.rotation, state.translation);
    }
    return accepted_step;
}

} // namespace

RansacStats ransacRelposeImpl(const std::vector<Point2D>& x1,
                              const std::vector<Point2D>& x2,
                              const RelativePoseOptions& opt,
                              CameraPose* best_model,
                              std::vector<char>* best_inliers,
                              const CameraRelativeData* camera_data) {
    RansacStats stats;
    if (best_model == nullptr || best_inliers == nullptr || x1.size() != x2.size() ||
        x1.size() < kSampleSize || opt.ransac.max_iterations == 0 || opt.max_error <= 0.0) return stats;
    const std::size_t point_count = camera_data != nullptr ? camera_data->rays1.size() : x1.size();
    if (point_count != x1.size() || camera_data != nullptr &&
        (camera_data->rays2.size() != point_count || camera_data->jacobians1.size() != point_count ||
         camera_data->jacobians2.size() != point_count)) return stats;
    if (!opt.ransac.score_initial_model) *best_model = CameraPose();
    best_inliers->assign(point_count, 0);
    const double threshold = opt.max_error * opt.max_error;
    Score best_score;
    bool have_best = false;
    std::size_t best_minimal_inliers = 0;
    double best_minimal_score = std::numeric_limits<double>::max();
    std::uint64_t rng = static_cast<std::uint64_t>(opt.ransac.seed);
    const std::size_t min_iter = std::min(opt.ransac.min_iterations, opt.ransac.max_iterations);
    std::size_t dynamic_max = opt.ransac.max_iterations;
    std::size_t prosac_k = kSampleSize, sample_k = 1;
    std::vector<std::size_t> growth(std::max(point_count, kSampleSize), 1);
    if (opt.ransac.progressive_sampling && point_count > kSampleSize) {
        double T = static_cast<double>(opt.ransac.max_prosac_iterations);
        for (std::size_t i = 0; i < kSampleSize; ++i) T *= double(kSampleSize - i) / double(point_count - i);
        std::size_t tp = 1;
        for (std::size_t n = kSampleSize; n < point_count; ++n) {
            const double next = T * double(n + 1) / double(n + 1 - kSampleSize);
            tp += static_cast<std::size_t>(std::ceil(next - T)); growth[n] = tp; T = next;
        }
    }
    auto rnd = [&]() { rng += UINT64_C(0x9e3779b97f4a7c15); std::uint64_t z = rng; z = (z ^ (z >> 30)) * UINT64_C(0xbf58476d1ce4e5b9); z = (z ^ (z >> 27)) * UINT64_C(0x94d049bb133111eb); return z ^ (z >> 31); };
    std::vector<char> cur_inliers;
    std::vector<Eigen::Vector3d> sx(kSampleSize), sy(kSampleSize);
    std::vector<Eigen::Matrix3d> Es;
    for (stats.iterations = 0; stats.iterations < opt.ransac.max_iterations; ++stats.iterations) {
        if (stats.iterations > min_iter && stats.iterations > dynamic_max) break;
        std::array<std::size_t, kSampleSize> sample;
        const bool prosac = opt.ransac.progressive_sampling && sample_k < opt.ransac.max_prosac_iterations && point_count > kSampleSize;
        const std::size_t subset = prosac ? prosac_k : point_count;
        for (std::size_t i = 0; i < kSampleSize; ++i) {
            bool dup; do { sample[i] = static_cast<std::size_t>(rnd() % (prosac && i + 1 == kSampleSize ? subset - 1 : subset)); dup = false; for (std::size_t j = 0; j < i; ++j) dup |= sample[j] == sample[i]; } while (dup);
        }
        if (prosac) sample[kSampleSize - 1] = subset - 1;
        if (prosac) { ++sample_k; if (sample_k < opt.ransac.max_prosac_iterations && sample_k > growth[subset - 1] && prosac_k < point_count) ++prosac_k; }
        for (std::size_t i = 0; i < kSampleSize; ++i) {
            if (camera_data != nullptr) {
                sx[i] = camera_data->rays1[sample[i]];
                sy[i] = camera_data->rays2[sample[i]];
            } else {
                sx[i] = homogeneousPoint(x1[sample[i]]).normalized();
                sy[i] = homogeneousPoint(x2[sample[i]]).normalized();
            }
        }
        Es.clear(); if (relpose_5pt(sx, sy, &Es) == 0) continue;
        for (std::size_t ei = 0; ei < Es.size(); ++ei) {
            std::vector<CameraPose> models;
            motionFromEssential(Es[ei], sx, sy, &models);
            for (std::size_t mi = 0; mi < models.size(); ++mi) {
                Score minimal = camera_data != nullptr
                    ? scorePoseCamera(models[mi], *camera_data, threshold, &cur_inliers)
                    : scorePose(models[mi], x1, x2, threshold, &cur_inliers);
                const bool selected = !have_best || minimal.inlier_count > best_minimal_inliers ||
                                      minimal.cost < best_minimal_score;
                if (!selected) continue;
                best_minimal_inliers = std::max(best_minimal_inliers, minimal.inlier_count);
                best_minimal_score = std::min(best_minimal_score, minimal.cost);
                CameraPose refined_model = models[mi];
                ++stats.refinements;
                std::vector<char> refinement_inliers;
                if (camera_data != nullptr) {
                    scorePoseCamera(models[mi], *camera_data, 5.0 * threshold, &refinement_inliers);
                    refineRelativePoseCamera(*camera_data, refinement_inliers, opt.bundle, &refined_model);
                } else {
                    scorePose(models[mi], x1, x2, 5.0 * threshold, &refinement_inliers);
                    refineRelativePose(x1, x2, refinement_inliers, opt.bundle, &refined_model);
                }
                std::vector<char> refined_inliers;
                Score refined = camera_data != nullptr
                    ? scorePoseCamera(refined_model, *camera_data, threshold, &refined_inliers)
                    : scorePose(refined_model, x1, x2, threshold, &refined_inliers);
                if (!have_best || refined.cost < best_score.cost) {
                    *best_model = refined_model;
                    *best_inliers = refined_inliers;
                    best_score = refined;
                    have_best = true;
                    dynamic_max = std::max(min_iter, dynamicIterationLimit(
                        refined.inlier_count, point_count, opt.ransac));
                }
            }
        }
    }
    if (!have_best || best_score.inlier_count < kSampleSize) { *best_model = CameraPose(); best_inliers->assign(point_count, 0); return stats; }
    const CameraPose original = *best_model;
    const bool final_refined = camera_data != nullptr
        ? refineRelativePoseCamera(*camera_data, *best_inliers, opt.bundle, best_model)
        : refineRelativePose(x1, x2, *best_inliers, opt.bundle, best_model);
    if (final_refined) {
        std::vector<char> refined;
        const Score score = camera_data != nullptr
            ? scorePoseCamera(*best_model, *camera_data, threshold, &refined)
            : scorePose(*best_model, x1, x2, threshold, &refined);
        if (betterScore(score, best_score)) { best_score = score; best_inliers->swap(refined); ++stats.refinements; } else *best_model = original;
    }
    stats.num_inliers = best_score.inlier_count; stats.inlier_ratio = double(stats.num_inliers) / double(point_count); stats.model_score = best_score.cost;
    return stats;
}

RansacStats ransac_relpose(const std::vector<Point2D>& x1,
                           const std::vector<Point2D>& x2,
                           const RelativePoseOptions& opt,
                           CameraPose* best_model,
                           std::vector<char>* best_inliers) {
    return ransacRelposeImpl(x1, x2, opt, best_model, best_inliers, nullptr);
}

RansacStats ransac_relpose_camera(const std::vector<Point2D>& x1,
                                  const std::vector<Point2D>& x2,
                                  const CameraRelativeData& data,
                                  const RelativePoseOptions& opt,
                                  CameraPose* best_model,
                                  std::vector<char>* best_inliers) {
    return ransacRelposeImpl(x1, x2, opt, best_model, best_inliers, &data);
}

RansacStats score_relpose_camera(const CameraPose& pose,
                                 const CameraRelativeData& data,
                                 double max_error,
                                 std::vector<char>* inliers) {
    RansacStats stats;
    if (inliers == nullptr || max_error <= 0.0) {
        return stats;
    }
    const Score score = scorePoseCamera(pose, data, max_error * max_error, inliers);
    stats.num_inliers = score.inlier_count;
    stats.inlier_ratio = !data.rays1.empty()
        ? static_cast<double>(score.inlier_count) / static_cast<double>(data.rays1.size())
        : 0.0;
    stats.model_score = score.cost;
    return stats;
}

RansacStats refine_relpose_camera(const CameraRelativeData& data,
                                  double max_error,
                                  const BundleOptions& bundle,
                                  CameraPose* pose,
                                  std::vector<char>* inliers) {
    RansacStats stats;
    if (pose == nullptr || inliers == nullptr || max_error <= 0.0) {
        return stats;
    }
    std::vector<char> current;
    const Score current_score = scorePoseCamera(*pose, data, max_error * max_error, &current);
    CameraPose refined = *pose;
    const bool refined_ok = refineRelativePoseCamera(data, current, bundle, &refined);
    if (refined_ok) {
        std::vector<char> refined_inliers;
        const Score refined_score = scorePoseCamera(
            refined, data, max_error * max_error, &refined_inliers);
        if (betterScore(refined_score, current_score)) {
            *pose = refined;
            current = std::move(refined_inliers);
            stats.num_inliers = refined_score.inlier_count;
            stats.model_score = refined_score.cost;
            ++stats.refinements;
        }
    }
    if (stats.num_inliers == 0) {
        stats.num_inliers = current_score.inlier_count;
        stats.model_score = current_score.cost;
    }
    stats.inlier_ratio = !data.rays1.empty()
        ? static_cast<double>(stats.num_inliers) / static_cast<double>(data.rays1.size())
        : 0.0;
    *inliers = std::move(current);
    return stats;
}

} // namespace poseliblyj
