#include "GpuEssentialRansac.h"

#if defined(SLAM_LYJ_WITH_VULKAN_ALIKED) && !defined(SLAM_LYJ_USE_EXTERNAL_POSELIB)

#include "PoselibLyj/five_point.h"
#include "lightglue_vulkan/compute.h"

#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#ifdef _WIN32
#include <windows.h>
extern "C" IMAGE_DOS_HEADER __ImageBase;
#else
#include <dlfcn.h>
#endif

namespace SLAM_LYJ_Tex
{
    namespace
    {
        namespace fs = std::filesystem;
        using Eigen::Matrix3d;
        using Eigen::Vector3d;
        using poseliblyj::CameraPose;
        using poseliblyj::CameraRelativeData;

        constexpr std::size_t kRansacIterations = 1000;
        constexpr std::size_t kCandidatesPerBatch = 1024;
        constexpr std::size_t kInitialCandidatesPerBatch = 512;
        const bool gpuRansacTrace = std::getenv("FASTSFM_GPU_RANSAC_TRACE") != nullptr;

        fs::path gpuAssetDirectory()
        {
#ifdef _WIN32
            std::wstring path(32768, L'\0');
            const DWORD size = GetModuleFileNameW(reinterpret_cast<HMODULE>(&__ImageBase),
                                                  path.data(), static_cast<DWORD>(path.size()));
            if (!size || size == path.size())
                throw std::runtime_error("Cannot locate ImageProcess_LYJ");
            path.resize(size);
            return fs::path(path).parent_path() / "aliked";
#else
            static const int moduleAnchor = 0;
            Dl_info info{};
            if (!dladdr(&moduleAnchor, &info) || !info.dli_fname)
                throw std::runtime_error("Cannot locate ImageProcess_LYJ");
            const auto dir = fs::absolute(info.dli_fname).parent_path();
            if (fs::is_directory(dir / "aliked")) return dir / "aliked";
            return dir.parent_path() / "bin" / "aliked";
#endif
        }

        // A single Vulkan compute context is shared by all matcher worker
        // threads. CPU minimal solving runs concurrently; only each scoring
        // batch holds the mutex and uses the GPU.
        class GpuScorer
        {
        public:
            bool score(const std::vector<lgvk::Vec4>& matchData,
                       uint32_t matchCount,
                       const std::vector<Matrix3d>& candidates,
                       float thresholdSquared,
                       std::vector<lgvk::Vec4>& output)
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (disabled_) return false;
                if (!ensureContext()) return false;
                const uint32_t candidateCount = static_cast<uint32_t>(candidates.size());
                if (matchCount == 0 || candidateCount == 0)
                {
                    output.clear();
                    return true;
                }

                try
                {
                    const std::size_t matchVectors = static_cast<std::size_t>(matchCount) * 6;
                    const std::size_t totalVectors = matchVectors + static_cast<std::size_t>(candidateCount) * 3;
                    if (gpuRansacTrace)
                        std::cerr << "[GPU-RANSAC] score M=" << matchCount
                                  << " C=" << candidateCount << std::endl;
                    gpu_->reserve(totalVectors * sizeof(lgvk::Vec4),
                                  static_cast<std::size_t>(candidateCount) * sizeof(lgvk::Vec4),
                                  totalVectors * sizeof(lgvk::Vec4));
                    lgvk::Vec4* host = gpu_->host();
                    std::memcpy(host, matchData.data(), matchVectors * sizeof(lgvk::Vec4));
                    for (uint32_t index = 0; index < candidateCount; ++index)
                    {
                        const Matrix3d& E = candidates[index];
                        const std::size_t base = matchVectors + static_cast<std::size_t>(index) * 3;
                        host[base + 0] = { static_cast<float>(E(0, 0)), static_cast<float>(E(1, 0)),
                                           static_cast<float>(E(2, 0)), 0.0f };
                        host[base + 1] = { static_cast<float>(E(0, 1)), static_cast<float>(E(1, 1)),
                                           static_cast<float>(E(2, 1)), 0.0f };
                        host[base + 2] = { static_cast<float>(E(0, 2)), static_cast<float>(E(1, 2)),
                                           static_cast<float>(E(2, 2)), 0.0f };
                    }

                    lgvk::Params params{};
                    params.rows = matchCount;
                    params.cols = candidateCount;
                    params.dst = static_cast<uint32_t>(matchVectors);
                    std::memcpy(&params.aux, &thresholdSquared, sizeof(params.aux));

                    gpu_->begin();
                    gpu_->upload(0, static_cast<uint32_t>(totalVectors));
                    gpu_->run(lgvk::Kernel::XScore, params, candidateCount);
                    gpu_->download(0, candidateCount, true);
                    gpu_->finish();
                    output.resize(candidateCount);
                    std::memcpy(output.data(), gpu_->host(),
                                static_cast<std::size_t>(candidateCount) * sizeof(lgvk::Vec4));
                    if (gpuRansacTrace)
                        std::cerr << "[GPU-RANSAC] scored C=" << candidateCount << std::endl;
                    return true;
                }
                catch (const std::exception& error)
                {
                    disabled_ = true;
                    std::cerr << "[GPU-RANSAC] scoring failed, using CPU PoseLib fallback: "
                              << error.what() << "\n";
                    gpu_.reset();
                    return false;
                }
            }

        private:
            bool ensureContext()
            {
                if (gpu_) return true;
                if (attempted_) return false;
                attempted_ = true;
                try
                {
                    gpu_ = std::make_unique<lgvk::Compute>(gpuAssetDirectory(), lgvk::Model::Ransac);
                    std::cout << "[GPU-RANSAC] device=" << gpu_->name
                              << ", tangent-Sampson is scored on Vulkan\n";
                    return true;
                }
                catch (const std::exception& error)
                {
                    disabled_ = true;
                    std::cerr << "[GPU-RANSAC] unavailable, using CPU PoseLib fallback: "
                              << error.what() << "\n";
                    return false;
                }
            }

            std::mutex mutex_;
            std::unique_ptr<lgvk::Compute> gpu_;
            bool attempted_ = false;
            bool disabled_ = false;
        };

        GpuScorer& sharedScorer()
        {
            // Intentionally alive until process exit: destroying a Vulkan
            // device from a DLL's static destructor can crash after the ICD has
            // already been torn down during process shutdown.
            static GpuScorer* scorer = new GpuScorer();
            return *scorer;
        }

        void packMatches(const CameraRelativeData& data, std::vector<lgvk::Vec4>& packed)
        {
            const std::size_t count = data.rays1.size();
            packed.resize(count * 6);
            for (std::size_t i = 0; i < count; ++i)
            {
                const Vector3d& r1 = data.rays1[i];
                const Vector3d& r2 = data.rays2[i];
                packed[i] = { static_cast<float>(r1.x()), static_cast<float>(r1.y()),
                              static_cast<float>(r1.z()), 0.0f };
                packed[count + i] = { static_cast<float>(r2.x()), static_cast<float>(r2.y()),
                                      static_cast<float>(r2.z()), 0.0f };
                const Eigen::Matrix<double, 3, 2>& j1 = data.jacobians1[i];
                const Eigen::Matrix<double, 3, 2>& j2 = data.jacobians2[i];
                packed[2 * count + 2 * i] = { static_cast<float>(j1(0, 0)), static_cast<float>(j1(1, 0)),
                                               static_cast<float>(j1(2, 0)), 0.0f };
                packed[2 * count + 2 * i + 1] = { static_cast<float>(j1(0, 1)), static_cast<float>(j1(1, 1)),
                                                   static_cast<float>(j1(2, 1)), 0.0f };
                packed[4 * count + 2 * i] = { static_cast<float>(j2(0, 0)), static_cast<float>(j2(1, 0)),
                                               static_cast<float>(j2(2, 0)), 0.0f };
                packed[4 * count + 2 * i + 1] = { static_cast<float>(j2(0, 1)), static_cast<float>(j2(1, 1)),
                                                   static_cast<float>(j2(2, 1)), 0.0f };
            }
        }

        std::vector<CameraPose> decomposeEssential(const Matrix3d& essential)
        {
            std::vector<CameraPose> poses;
            if (!essential.allFinite()) return poses;

            Eigen::JacobiSVD<Matrix3d> svd(essential, Eigen::ComputeFullU | Eigen::ComputeFullV);
            Matrix3d U = svd.matrixU();
            Matrix3d V = svd.matrixV();
            if (U.determinant() < 0.0) U.col(2) *= -1.0;
            if (V.determinant() < 0.0) V.col(2) *= -1.0;

            Matrix3d W;
            W << 0.0, -1.0, 0.0,
                 1.0, 0.0, 0.0,
                 0.0, 0.0, 1.0;
            const Matrix3d rotation1 = U * W * V.transpose();
            const Matrix3d rotation2 = U * W.transpose() * V.transpose();
            const Vector3d translation = U.col(2).normalized();
            if (!rotation1.allFinite() || !rotation2.allFinite() || !translation.allFinite())
                return poses;
            poses.emplace_back(rotation1, translation);
            poses.emplace_back(rotation1, -translation);
            poses.emplace_back(rotation2, translation);
            poses.emplace_back(rotation2, -translation);
            return poses;
        }

        bool betterScore(const poseliblyj::RansacStats& candidate, const poseliblyj::RansacStats& current)
        {
            const double tolerance = 1e-12 * std::max(1.0, std::abs(current.model_score));
            return candidate.model_score + tolerance < current.model_score ||
                   (std::abs(candidate.model_score - current.model_score) <= tolerance &&
                    candidate.num_inliers > current.num_inliers);
        }
    }

    GpuEssentialRansacResult gpuEssentialRansac(
        const CameraRelativeData& data,
        double max_error,
        const poseliblyj::BundleOptions& bundle,
        std::uint64_t seed,
        bool refine_pose)
    {
        GpuEssentialRansacResult result;
        const std::size_t pointCount = data.rays1.size();
        if (pointCount < 5 || data.rays2.size() != pointCount ||
            data.jacobians1.size() != pointCount || data.jacobians2.size() != pointCount ||
            !std::isfinite(max_error) || max_error <= 0.0)
        {
            return result;
        }

        const auto gpu_ransac_t0 = std::chrono::steady_clock::now();
        double cpu_five_point_ms = 0.0;
        double gpu_score_ms = 0.0;
        std::vector<lgvk::Vec4> packed;
        packMatches(data, packed);
        const auto gpu_ransac_pack_end = std::chrono::steady_clock::now();
        std::vector<lgvk::Vec4> scores;
        std::vector<Vector3d> sample1(5), sample2(5);
        std::vector<Matrix3d> essentialBuffer;
        essentialBuffer.reserve(kCandidatesPerBatch + 12);
        std::vector<Matrix3d> minimalModels;
        minimalModels.reserve(16);

        if (seed == 0)
        {
            uint64_t bits = 0;
            std::memcpy(&bits, &data.rays1[0].x(), sizeof(bits));
            seed = bits ^ (static_cast<uint64_t>(pointCount) * 0x9e3779b97f4a7c15ULL);
            if (seed == 0) seed = 0x243f6a8885a308d3ULL;
        }
        std::uint64_t rng = seed;
        auto random = [&rng]() {
            rng += 0x9e3779b97f4a7c15ULL;
            std::uint64_t z = rng;
            z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
            z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
            return z ^ (z >> 31);
        };

        Matrix3d bestEssential = Matrix3d::Zero();
        double bestCost = std::numeric_limits<double>::infinity();
        uint32_t bestInlierCount = 0;
        const float thresholdSquared = static_cast<float>(max_error * max_error);

        auto scoreBatch = [&]() -> bool {
            if (essentialBuffer.empty()) return true;
            if (gpuRansacTrace)
                std::cerr << "[GPU-RANSAC] batch candidates=" << essentialBuffer.size()
                          << " points=" << pointCount << std::endl;
            const auto score_t0 = std::chrono::steady_clock::now();
            const bool score_ok = sharedScorer().score(packed, static_cast<uint32_t>(pointCount),
                                      essentialBuffer, thresholdSquared, scores);
            gpu_score_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - score_t0).count();
            if (!score_ok)
            {
                return false;
            }
            for (std::size_t i = 0; i < essentialBuffer.size(); ++i)
            {
                const float count = scores[i].x;
                const float cost = scores[i].y;
                if (!std::isfinite(cost) || !std::isfinite(count)) continue;
                const double value = static_cast<double>(cost);
                const uint32_t inliers = static_cast<uint32_t>(std::max(0.0f, count));
                if (value < bestCost - 1e-12 ||
                    (std::abs(value - bestCost) <= 1e-12 && inliers > bestInlierCount))
                {
                    bestEssential = essentialBuffer[i];
                    bestCost = value;
                    bestInlierCount = inliers;
                }
                ++result.candidates;
            }
            essentialBuffer.clear();
            return true;
        };

        auto shouldStopEarly = [&]() {
            if (result.candidates == 0 || bestInlierCount < 5)
                return false;
            const double ratio = static_cast<double>(bestInlierCount) /
                                 static_cast<double>(pointCount);
            if (ratio <= 0.0) return false;
            const double allInlierSample = std::pow(ratio, 5.0);
            double trials = 0.0;
            if (allInlierSample < 1.0 - 1e-12)
            {
                if (allInlierSample <= 0.0) return false;
                trials = std::ceil(
                    std::log(1.0 - 0.9999) / std::log1p(-allInlierSample) * 3.0);
            }
            const std::size_t needed = static_cast<std::size_t>(
                std::max(32.0, std::min(static_cast<double>(kRansacIterations), trials)));
            return result.iterations >= needed;
        };

        std::size_t candidateBatchLimit = kInitialCandidatesPerBatch;
        for (std::size_t iteration = 0; iteration < kRansacIterations; ++iteration)
        {
            std::array<uint32_t, 5> sample{};
            for (std::size_t k = 0; k < sample.size(); ++k)
            {
                uint32_t candidate = 0;
                bool duplicate = true;
                do
                {
                    candidate = static_cast<uint32_t>(random() % pointCount);
                    duplicate = false;
                    for (std::size_t previous = 0; previous < k; ++previous)
                        duplicate = duplicate || sample[previous] == candidate;
                } while (duplicate);
                sample[k] = candidate;
                sample1[k] = data.rays1[candidate];
                sample2[k] = data.rays2[candidate];
            }
            minimalModels.clear();
            const auto five_point_t0 = std::chrono::steady_clock::now();
            const int five_point_ret = poseliblyj::relpose_5pt(sample1, sample2, &minimalModels);
            cpu_five_point_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - five_point_t0).count();
            if (five_point_ret != 0)
            {
                for (const Matrix3d& E : minimalModels)
                {
                    if (E.allFinite()) essentialBuffer.push_back(E);
                }
            }
            result.iterations = iteration + 1;
            if (essentialBuffer.size() >= candidateBatchLimit)
            {
                if (!scoreBatch()) return result;
                if (shouldStopEarly())
                    break;
                candidateBatchLimit = kCandidatesPerBatch;
            }
        }
        if (!scoreBatch()) return result;
        const auto gpu_ransac_loop_end = std::chrono::steady_clock::now();
        if (gpuRansacTrace)
            std::cerr << "[GPU-RANSAC] ransac done bestCost=" << bestCost
                      << " bestInliers=" << bestInlierCount << std::endl;
        if (bestEssential.isZero(0.0) || !std::isfinite(bestCost) || bestInlierCount < 5)
        {
            return result;
        }

        const auto gpu_ransac_pose_t0 = std::chrono::steady_clock::now();
        CameraPose bestPose;
        std::vector<char> bestMask;
        poseliblyj::RansacStats bestPoseStats;
        bool havePose = false;
        for (const CameraPose& pose : decomposeEssential(bestEssential))
        {
            std::vector<char> mask;
            const poseliblyj::RansacStats stats = poseliblyj::score_relpose_camera(
                pose, data, max_error, &mask);
            if (!havePose || betterScore(stats, bestPoseStats))
            {
                bestPose = pose;
                bestMask = std::move(mask);
                bestPoseStats = stats;
                havePose = true;
            }
        }
        if (!havePose)
            return result;
        const auto gpu_ransac_pose_t1 = std::chrono::steady_clock::now();

        // Texture-mesh alignment only needs the inlier mask: skip the CPU
        // Jacobian (bundle) refinement, keep the RANSAC pose/mask as is.
        const poseliblyj::RansacStats refinedStats = refine_pose
            ? poseliblyj::refine_relpose_camera(data, max_error, bundle, &bestPose, &bestMask)
            : bestPoseStats;
        const auto gpu_ransac_refine_end = std::chrono::steady_clock::now();
        if (gpuRansacTrace)
            std::cerr << "[GPU-RANSAC] refined inliers=" << bestMask.size()
                      << " count=" << refinedStats.num_inliers << std::endl;
        if (bestMask.size() != pointCount)
            return result;
        result.pose = bestPose;
        result.inliers = std::move(bestMask);
        result.valid = true;
        (void)refinedStats;
        if (gpuRansacTrace)
        {
            const double total_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - gpu_ransac_t0).count();
            auto ms = [](const auto& a, const auto& b) {
                return std::chrono::duration<double, std::milli>(b - a).count();
            };
            std::cerr << "[GPU-RANSAC] timing: points=" << pointCount
                      << " iterations=" << result.iterations
                      << " candidates=" << result.candidates
                      << " pack_ms=" << ms(gpu_ransac_t0, gpu_ransac_pack_end)
                      << " loop_ms=" << ms(gpu_ransac_pack_end, gpu_ransac_loop_end)
                      << " cpu_5pt_ms=" << cpu_five_point_ms
                      << " gpu_score_ms=" << gpu_score_ms
                      << " loop_other_ms=" << (ms(gpu_ransac_pack_end, gpu_ransac_loop_end) - cpu_five_point_ms - gpu_score_ms)
                      << " pose_choose_ms=" << ms(gpu_ransac_pose_t0, gpu_ransac_pose_t1)
                      << " refine_ms=" << ms(gpu_ransac_pose_t1, gpu_ransac_refine_end)
                      << " total_ms=" << total_ms << "\n";
        }
        return result;
    }
}

#endif
