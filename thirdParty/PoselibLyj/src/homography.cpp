#include "PoselibLyj/homography.h"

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

const std::size_t kSampleSize = 4;
const double kEpsilon = 1e-12;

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

bool normalizeHomography(Eigen::Matrix3d* homography) {
    if (homography == nullptr || !hasOnlyFiniteValues(*homography)) {
        return false;
    }
    const double scale = homography->cwiseAbs().maxCoeff();
    if (!std::isfinite(scale) || scale < kEpsilon) {
        return false;
    }
    *homography /= scale;
    if (homography->determinant() < 0.0) {
        *homography = -*homography;
    }
    return std::abs(homography->determinant()) > kEpsilon;
}

bool normalizationTransform(const std::vector<Point2D>& points,
                            const std::vector<std::size_t>& indices,
                            Eigen::Matrix3d* transform) {
    if (indices.empty() || transform == nullptr) {
        return false;
    }
    Eigen::Vector2d center = Eigen::Vector2d::Zero();
    for (std::size_t position = 0; position < indices.size(); ++position) {
        center += points[indices[position]];
    }
    center /= static_cast<double>(indices.size());

    double mean_squared_distance = 0.0;
    for (std::size_t position = 0; position < indices.size(); ++position) {
        mean_squared_distance += (points[indices[position]] - center).squaredNorm();
    }
    mean_squared_distance /= static_cast<double>(indices.size());
    if (!std::isfinite(mean_squared_distance) || mean_squared_distance < kEpsilon) {
        return false;
    }

    const double scale = std::sqrt(2.0 / mean_squared_distance);
    *transform << scale, 0.0, -scale * center.x(),
                  0.0, scale, -scale * center.y(),
                  0.0, 0.0, 1.0;
    return true;
}

bool fitHomography(const std::vector<Point2D>& x1,
                   const std::vector<Point2D>& x2,
                   const std::vector<std::size_t>& indices,
                   Eigen::Matrix3d* homography) {
    if (indices.size() < kSampleSize || homography == nullptr) {
        return false;
    }

    Eigen::Matrix3d transform1;
    Eigen::Matrix3d transform2;
    if (!normalizationTransform(x1, indices, &transform1) ||
        !normalizationTransform(x2, indices, &transform2)) {
        return false;
    }

    Eigen::MatrixXd constraints(2 * static_cast<int>(indices.size()), 9);
    for (std::size_t position = 0; position < indices.size(); ++position) {
        const Eigen::Vector3d point1 = transform1 * homogeneousPoint(x1[indices[position]]);
        const Eigen::Vector3d point2 = transform2 * homogeneousPoint(x2[indices[position]]);
        const double x = point1.x();
        const double y = point1.y();
        const double u = point2.x();
        const double v = point2.y();
        constraints.row(2 * static_cast<int>(position)) <<
            -x, -y, -1.0, 0.0, 0.0, 0.0, u * x, u * y, u;
        constraints.row(2 * static_cast<int>(position) + 1) <<
            0.0, 0.0, 0.0, -x, -y, -1.0, v * x, v * y, v;
    }

    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(constraints, Eigen::ComputeFullV);
    if (svd.matrixV().cols() != 9) {
        return false;
    }
    const Eigen::VectorXd solution = svd.matrixV().col(8);
    Eigen::Matrix3d normalized;
    normalized << solution(0), solution(1), solution(2),
                  solution(3), solution(4), solution(5),
                  solution(6), solution(7), solution(8);
    *homography = transform2.inverse() * normalized * transform1;
    return normalizeHomography(homography);
}

double signedTriangleArea(const Point2D& a, const Point2D& b, const Point2D& c) {
    return (b.x() - a.x()) * (c.y() - a.y()) -
           (b.y() - a.y()) * (c.x() - a.x());
}

bool validFourPointConfiguration(const std::vector<Point2D>& x1,
                                 const std::vector<Point2D>& x2,
                                 bool check_orientation) {
    const int triples[4][3] = {{0, 1, 2}, {0, 1, 3}, {0, 2, 3}, {1, 2, 3}};
    Eigen::Vector2d minimum1 = x1[0];
    Eigen::Vector2d maximum1 = x1[0];
    Eigen::Vector2d minimum2 = x2[0];
    Eigen::Vector2d maximum2 = x2[0];
    for (std::size_t index = 1; index < kSampleSize; ++index) {
        minimum1 = minimum1.cwiseMin(x1[index]);
        maximum1 = maximum1.cwiseMax(x1[index]);
        minimum2 = minimum2.cwiseMin(x2[index]);
        maximum2 = maximum2.cwiseMax(x2[index]);
    }
    const double scale1 = std::max(1.0, (maximum1 - minimum1).maxCoeff());
    const double scale2 = std::max(1.0, (maximum2 - minimum2).maxCoeff());
    const double tolerance1 = 1e-10 * scale1 * scale1;
    const double tolerance2 = 1e-10 * scale2 * scale2;
    int orientation_sign = 0;
    for (int index = 0; index < 4; ++index) {
        const double area1 = signedTriangleArea(
            x1[triples[index][0]], x1[triples[index][1]], x1[triples[index][2]]);
        const double area2 = signedTriangleArea(
            x2[triples[index][0]], x2[triples[index][1]], x2[triples[index][2]]);
        if (std::abs(area1) <= tolerance1 || std::abs(area2) <= tolerance2) {
            return false;
        }
        if (check_orientation) {
            const int current_sign = area1 * area2 > 0.0 ? 1 : -1;
            if (orientation_sign != 0 && current_sign != orientation_sign) {
                return false;
            }
            orientation_sign = current_sign;
        }
    }
    return true;
}

double normalizePoints(std::vector<Point2D>* x1, std::vector<Point2D>* x2,
                       Eigen::Matrix3d* T1, Eigen::Matrix3d* T2) {
    T1->setIdentity(); T2->setIdentity();
    Eigen::Vector2d c1 = Eigen::Vector2d::Zero(), c2 = Eigen::Vector2d::Zero();
    for (std::size_t i = 0; i < x1->size(); ++i) { c1 += (*x1)[i]; c2 += (*x2)[i]; }
    c1 /= double(x1->size()); c2 /= double(x2->size());
    T1->block<2,1>(0,2) = -c1; T2->block<2,1>(0,2) = -c2;
    double scale = 0.0;
    for (std::size_t i = 0; i < x1->size(); ++i) { (*x1)[i] -= c1; (*x2)[i] -= c2; scale += (*x1)[i].norm() + (*x2)[i].norm(); }
    scale /= std::sqrt(2.0) * double(x1->size());
    if (!std::isfinite(scale) || scale < kEpsilon) return 1.0;
    for (std::size_t i = 0; i < x1->size(); ++i) { (*x1)[i] /= scale; (*x2)[i] /= scale; }
    T1->block<2,3>(0,0) *= 1.0 / scale; T2->block<2,3>(0,0) *= 1.0 / scale;
    return scale;
}

struct Score {
    std::size_t inlier_count = 0;
    double cost = std::numeric_limits<double>::max();
};

double transferSquaredError(const Eigen::Matrix3d& homography,
                            const Point2D& point1,
                            const Point2D& point2) {
    const Eigen::Vector3d projected = homography * homogeneousPoint(point1);
    if (!hasOnlyFiniteValues(projected) || std::abs(projected.z()) < kEpsilon) {
        return std::numeric_limits<double>::infinity();
    }
    const double dx = projected.x() / projected.z() - point2.x();
    const double dy = projected.y() / projected.z() - point2.y();
    return dx * dx + dy * dy;
}

Score scoreHomography(const Eigen::Matrix3d& homography,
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
        const double error = transferSquaredError(homography, x1[index], x2[index]);
        const bool is_inlier = error < squared_threshold;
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
    const double probability = clampValue(options.success_prob, kEpsilon, 1.0 - kEpsilon);
    const double trials = std::log1p(-probability) / std::log1p(-good_sample_probability);
    const double requested = std::ceil(trials * std::max(1.0, options.dyn_num_trials_mult));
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

std::uint64_t splitmix64(std::uint64_t* state) {
    *state += UINT64_C(0x9e3779b97f4a7c15);
    std::uint64_t z = *state;
    z = (z ^ (z >> 30)) * UINT64_C(0xbf58476d1ce4e5b9);
    z = (z ^ (z >> 27)) * UINT64_C(0x94d049bb133111eb);
    return z ^ (z >> 31);
}

void drawSample(std::uint64_t* generator,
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
    for (std::size_t sample_index = 0; sample_index < random_count; ++sample_index) {
        std::size_t candidate = 0;
        do {
            candidate = static_cast<std::size_t>(splitmix64(generator) % (random_upper + 1));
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

double robustWeight(double residual_norm, const BundleOptions& options) {
    const double scale = std::max(options.loss_scale, kEpsilon);
    const double normalized_squared = residual_norm * residual_norm / (scale * scale);
    switch (options.loss_type) {
    case BundleOptions::TRIVIAL:
        return 1.0;
    case BundleOptions::TRUNCATED:
    case BundleOptions::TRUNCATED_LE_ZACH:
        return residual_norm <= scale ? 1.0 : 0.0;
    case BundleOptions::HUBER:
        return residual_norm <= scale ? 1.0 : scale / residual_norm;
    case BundleOptions::TRUNCATED_CAUCHY:
        return residual_norm <= scale ? 1.0 / (1.0 + normalized_squared) : 0.0;
    case BundleOptions::CAUCHY:
    default:
        return 1.0 / (1.0 + normalized_squared);
    }
}

double robustCost(double residual_norm, const BundleOptions& options) {
    const double scale = std::max(options.loss_scale, kEpsilon);
    const double squared = residual_norm * residual_norm;
    switch (options.loss_type) {
    case BundleOptions::TRIVIAL:
        return 0.5 * squared;
    case BundleOptions::TRUNCATED:
    case BundleOptions::TRUNCATED_LE_ZACH:
        return 0.5 * std::min(squared, scale * scale);
    case BundleOptions::HUBER:
        return residual_norm <= scale
            ? 0.5 * squared
            : scale * (residual_norm - 0.5 * scale);
    case BundleOptions::TRUNCATED_CAUCHY:
        return 0.5 * scale * scale *
               std::log1p(std::min(squared / (scale * scale), 1.0));
    case BundleOptions::CAUCHY:
    default:
        return 0.5 * scale * scale * std::log1p(squared / (scale * scale));
    }
}

int fixedHomographyCoefficient(const Eigen::Matrix3d& homography) {
    int fixed_index = 0;
    double maximum = 0.0;
    for (int index = 0; index < 9; ++index) {
        const double value = std::abs(homography(index / 3, index % 3));
        if (value > maximum) {
            maximum = value;
            fixed_index = index;
        }
    }
    return fixed_index;
}

void applyHomographyStep(Eigen::Matrix3d* homography,
                         int fixed_index,
                         const Eigen::Matrix<double, 8, 1>& step) {
    int parameter = 0;
    for (int index = 0; index < 9; ++index) {
        if (index == fixed_index) {
            continue;
        }
        (*homography)(index / 3, index % 3) += step(parameter++);
    }
}

double homographyCost(const Eigen::Matrix3d& homography,
                      const std::vector<Point2D>& x1,
                      const std::vector<Point2D>& x2,
                      const std::vector<std::size_t>& indices,
                      const BundleOptions& options) {
    double cost = 0.0;
    for (std::size_t position = 0; position < indices.size(); ++position) {
        const std::size_t index = indices[position];
        const double squared_error = transferSquaredError(homography, x1[index], x2[index]);
        if (!std::isfinite(squared_error)) {
            return std::numeric_limits<double>::infinity();
        }
        cost += robustCost(std::sqrt(squared_error), options);
    }
    return cost;
}

bool refineHomography(const std::vector<Point2D>& x1,
                      const std::vector<Point2D>& x2,
                      const std::vector<char>& inliers,
                      const BundleOptions& options,
                      Eigen::Matrix3d* homography) {
    const std::vector<std::size_t> indices = inlierIndices(inliers);
    if (homography == nullptr || indices.size() < kSampleSize ||
        options.max_iterations == 0 || !normalizeHomography(homography)) {
        return false;
    }

    const int fixed_index = fixedHomographyCoefficient(*homography);
    double cost = homographyCost(*homography, x1, x2, indices, options);
    double lambda = clampValue(options.initial_lambda, options.min_lambda, options.max_lambda);
    bool accepted_step = false;
    for (std::size_t iteration = 0; iteration < options.max_iterations; ++iteration) {
        Eigen::Matrix<double, 8, 8> hessian = Eigen::Matrix<double, 8, 8>::Zero();
        Eigen::Matrix<double, 8, 1> gradient = Eigen::Matrix<double, 8, 1>::Zero();
        for (std::size_t position = 0; position < indices.size(); ++position) {
            const std::size_t index = indices[position];
            const double x = x1[index].x();
            const double y = x1[index].y();
            const Eigen::Vector3d projected = *homography * homogeneousPoint(x1[index]);
            if (std::abs(projected.z()) < kEpsilon || !hasOnlyFiniteValues(projected)) {
                continue;
            }
            const double inverse_z = 1.0 / projected.z();
            const double u = projected.x() * inverse_z;
            const double v = projected.y() * inverse_z;
            const Eigen::Vector2d residual(u - x2[index].x(), v - x2[index].y());
            Eigen::Matrix<double, 2, 9> full_jacobian;
            full_jacobian <<
                x * inverse_z, y * inverse_z, inverse_z,
                0.0, 0.0, 0.0,
                -u * x * inverse_z, -u * y * inverse_z, -u * inverse_z,
                0.0, 0.0, 0.0,
                x * inverse_z, y * inverse_z, inverse_z,
                -v * x * inverse_z, -v * y * inverse_z, -v * inverse_z;
            Eigen::Matrix<double, 2, 8> jacobian;
            int parameter = 0;
            for (int coefficient = 0; coefficient < 9; ++coefficient) {
                if (coefficient != fixed_index) {
                    jacobian.col(parameter++) = full_jacobian.col(coefficient);
                }
            }
            const double weight = robustWeight(residual.norm(), options);
            hessian.noalias() += weight * jacobian.transpose() * jacobian;
            gradient.noalias() += weight * jacobian.transpose() * residual;
        }

        if (!hasOnlyFiniteValues(hessian) || !hasOnlyFiniteValues(gradient) ||
            gradient.lpNorm<Eigen::Infinity>() <= options.gradient_tol) {
            break;
        }
        Eigen::Matrix<double, 8, 8> damped_hessian = hessian;
        for (int diagonal = 0; diagonal < 8; ++diagonal) {
            damped_hessian(diagonal, diagonal) +=
                lambda * std::max(1.0, hessian(diagonal, diagonal));
        }
        const Eigen::Matrix<double, 8, 1> step = damped_hessian.ldlt().solve(-gradient);
        if (!hasOnlyFiniteValues(step)) {
            lambda = std::min(options.max_lambda, lambda * 10.0);
            continue;
        }
        if (step.norm() <= options.step_tol) {
            break;
        }

        Eigen::Matrix3d candidate = *homography;
        applyHomographyStep(&candidate, fixed_index, step);
        const double candidate_cost = homographyCost(candidate, x1, x2, indices, options);
        if (std::isfinite(candidate_cost) && candidate_cost < cost) {
            const double relative_improvement =
                (cost - candidate_cost) / std::max(1.0, std::abs(cost));
            *homography = candidate;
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
    normalizeHomography(homography);
    return accepted_step;
}

} // namespace

int homography_4pt(const std::vector<Point3D>& x1,
                   const std::vector<Point3D>& x2,
                   Eigen::Matrix3d* homography,
                   bool check_orientation) {
    if (homography == nullptr || x1.size() < 4 || x2.size() < 4) return 0;
    if (check_orientation) {
        Eigen::Vector3d p = x1[0].cross(x1[1]), q = x2[0].cross(x2[1]);
        if (p.dot(x1[2]) * q.dot(x2[2]) < 0.0 || p.dot(x1[3]) * q.dot(x2[3]) < 0.0) return 0;
        p = x1[2].cross(x1[3]); q = x2[2].cross(x2[3]);
        if (p.dot(x1[0]) * q.dot(x2[0]) < 0.0 || p.dot(x1[1]) * q.dot(x2[1]) < 0.0) return 0;
    }
    std::array<Eigen::Vector3d, 4> a, b;
    for (int i = 0; i < 4; ++i) {
        if (!hasOnlyFiniteValues(x1[i]) || !hasOnlyFiniteValues(x2[i]) || std::abs(x1[i].z()) < kEpsilon || std::abs(x2[i].z()) < kEpsilon) return 0;
        a[i] = x1[i] / x1[i].z(); b[i] = x2[i] / x2[i].z();
    }
    const double n1x=b[1].x()-b[0].x(), p1x=b[2].x()-b[0].x(), q1x=b[3].x()-b[0].x();
    const double n1y=b[1].y()-b[0].y(), p1y=b[2].y()-b[0].y(), q1y=b[3].y()-b[0].y();
    const double n0x=a[1].x()-a[0].x(), p0x=a[2].x()-a[0].x(), q0x=a[3].x()-a[0].x();
    const double n0y=a[1].y()-a[0].y(), p0y=a[2].y()-a[0].y(), q0y=a[3].y()-a[0].y();
    const double f1=n0x*p0y-n0y*p0x, q3x=p0y*q0x-p0x*q0y, q3y=n0x*q0y-n0y*q0x;
    const double f2=n1x*p1y-n1y*p1x, q4x=p1y*q1x-p1x*q1y, q4y=n1x*q1y-n1y*q1x;
    const double tt1=f1-q3x-q3y;
    const double C11=q3y*q4x*tt1, C22=q3x*q4y*tt1, C33=q3x*q3y*(f2-q4x-q4y);
    const double C31=C11-C33, C32=C22-C33, tt3=b[0].x()*C33, tt4=b[0].y()*C33;
    const double h111=b[1].x()*C11-tt3, h112=b[2].x()*C22-tt3, h121=b[1].y()*C11-tt4, h122=b[2].y()*C22-tt4;
    Eigen::Matrix<double,9,1> h;
    h[0]=h111*p0y-h112*n0y; h[1]=h112*n0x-h111*p0x;
    h[3]=h121*p0y-h122*n0y; h[4]=h122*n0x-h121*p0x;
    h[6]=C31*p0y-C32*n0y; h[7]=C32*n0x-C31*p0x;
    h[2]=tt3*f1-h[0]*a[0].x()-h[1]*a[0].y(); h[5]=tt4*f1-h[3]*a[0].x()-h[4]*a[0].y(); h[8]=C33*f1-h[6]*a[0].x()-h[7]*a[0].y();
    *homography = Eigen::Map<const Eigen::Matrix3d>(h.data()).transpose();
    homography->normalize();
    return std::abs(homography->determinant()) < 1e-8 ? 0 : 1;
}

RansacStats ransac_homography(const std::vector<Point2D>& x1,
                              const std::vector<Point2D>& x2,
                              const HomographyOptions& options,
                              Eigen::Matrix3d* homography,
                              std::vector<char>* inliers) {
    RansacStats stats;
    if (homography == nullptr || inliers == nullptr) {
        return stats;
    }
    if (!options.ransac.score_initial_model) {
        *homography = Eigen::Matrix3d::Identity();
    }
    inliers->assign(x1.size(), 0);
    if (x1.size() != x2.size() || x1.size() < kSampleSize ||
        !std::isfinite(options.max_error) || options.max_error <= 0.0 ||
        options.ransac.max_iterations == 0) {
        return stats;
    }
    for (std::size_t index = 0; index < x1.size(); ++index) {
        if (!hasOnlyFiniteValues(x1[index]) || !hasOnlyFiniteValues(x2[index])) {
            return stats;
        }
    }

    const double squared_threshold = options.max_error * options.max_error;
    Score best_score;
    if (options.ransac.score_initial_model && normalizeHomography(homography)) {
        best_score = scoreHomography(*homography, x1, x2, squared_threshold, inliers);
    }

    std::uint64_t generator = static_cast<std::uint64_t>(options.ransac.seed);
    std::size_t iteration_limit = options.ransac.max_iterations;
    const std::size_t minimum_iterations =
        std::min(options.ransac.min_iterations, options.ransac.max_iterations);
    std::array<std::size_t, kSampleSize> sample;
    std::vector<Point3D> sample_x1(kSampleSize);
    std::vector<Point3D> sample_x2(kSampleSize);
    std::vector<char> current_inliers;
    const std::vector<std::size_t> prosac_growth =
        makeProsacGrowth(x1.size(), options.ransac.max_prosac_iterations);
    std::size_t prosac_subset_size = kSampleSize;

    for (std::size_t iteration = 0; iteration < iteration_limit; ++iteration) {
        drawSample(&generator, x1.size(), iteration, options.ransac,
                   prosac_growth, &prosac_subset_size, &sample);
        for (std::size_t sample_index = 0; sample_index < kSampleSize; ++sample_index) {
            sample_x1[sample_index] = homogeneousPoint(x1[sample[sample_index]]);
            sample_x2[sample_index] = homogeneousPoint(x2[sample[sample_index]]);
        }
        Eigen::Matrix3d candidate;
        if (homography_4pt(sample_x1, sample_x2, &candidate, true) == 0) {
            stats.iterations = iteration + 1;
            continue;
        }
        Score candidate_score = scoreHomography(
            candidate, x1, x2, squared_threshold, &current_inliers);
        if (!betterScore(candidate_score, best_score)) {
            stats.iterations = iteration + 1;
            continue;
        }

        for (int local_iteration = 0; local_iteration < 3; ++local_iteration) {
            const std::vector<std::size_t> indices = inlierIndices(current_inliers);
            Eigen::Matrix3d locally_refined;
            if (indices.size() < kSampleSize ||
                !fitHomography(x1, x2, indices, &locally_refined)) {
                break;
            }
            ++stats.refinements;
            std::vector<char> refined_inliers;
            const Score refined_score = scoreHomography(
                locally_refined, x1, x2, squared_threshold, &refined_inliers);
            if (!betterScore(refined_score, candidate_score)) {
                break;
            }
            candidate = locally_refined;
            candidate_score = refined_score;
            current_inliers.swap(refined_inliers);
        }

        *homography = candidate;
        best_score = candidate_score;
        *inliers = current_inliers;
        iteration_limit = std::min(
            iteration_limit,
            std::max(minimum_iterations,
                     dynamicIterationLimit(best_score.inlier_count, x1.size(), options.ransac)));
        stats.iterations = iteration + 1;
    }

    if (best_score.inlier_count < kSampleSize) {
        *homography = Eigen::Matrix3d::Identity();
        inliers->assign(x1.size(), 0);
        return stats;
    }

    const Eigen::Matrix3d model_before_refinement = *homography;
    if (refineHomography(x1, x2, *inliers, options.bundle, homography)) {
        std::vector<char> refined_inliers;
        const Score refined_score = scoreHomography(
            *homography, x1, x2, squared_threshold, &refined_inliers);
        if (refined_score.cost <= best_score.cost && refined_score.inlier_count >= kSampleSize) {
            best_score = refined_score;
            inliers->swap(refined_inliers);
            ++stats.refinements;
        } else {
            *homography = model_before_refinement;
        }
    }

    stats.num_inliers = best_score.inlier_count;
    stats.inlier_ratio = static_cast<double>(stats.num_inliers) /
                         static_cast<double>(x1.size());
    stats.model_score = best_score.cost;
    return stats;
}

RansacStats estimate_homography(const std::vector<Point2D>& x1,
                                const std::vector<Point2D>& x2,
                                const HomographyOptions& options,
                                Eigen::Matrix3d* homography,
                                std::vector<char>* inliers) {
    if (homography == nullptr || inliers == nullptr || x1.size() != x2.size() || x1.size() < 4) return RansacStats();
    std::vector<Point2D> nx1 = x1, nx2 = x2;
    Eigen::Matrix3d T1, T2;
    const double scale = normalizePoints(&nx1, &nx2, &T1, &T2);
    HomographyOptions scaled = options;
    scaled.max_error /= scale;
    scaled.bundle.loss_scale /= scale;
    if (options.ransac.score_initial_model) {
        *homography = T2 * (*homography) * T1.inverse();
        homography->normalize();
    }
    RansacStats stats = ransac_homography(nx1, nx2, scaled, homography, inliers);
    *homography = T2.inverse() * (*homography) * T1;
    homography->normalize();
    return stats;
}

} // namespace poseliblyj
