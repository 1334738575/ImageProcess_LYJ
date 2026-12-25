#include "AlikedFeatureMatcher.h"

#ifdef SLAM_LYJ_WITH_VULKAN_ALIKED
#include <lgvk/aliked.h>
#include "lightglue_vulkan/matching.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <unordered_map>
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
        using Clock = std::chrono::steady_clock;
        using Ray = Eigen::Vector3f;
        constexpr float pi = 3.14159265358979323846f;
        constexpr float band = 1.5f * pi / 180.f;

        std::filesystem::path assetDirectory()
        {
#ifdef _WIN32
            std::wstring path(32768, L'\0');
            const DWORD size = GetModuleFileNameW(reinterpret_cast<HMODULE>(&__ImageBase),
                                                  path.data(), static_cast<DWORD>(path.size()));
            if (!size || size == path.size()) throw std::runtime_error("Cannot locate ImageProcess_LYJ");
            path.resize(size);
            return std::filesystem::path(path).parent_path() / "aliked";
#else
            // The host can be a Python interpreter outside the installation.
            static const int moduleAnchor = 0;
            Dl_info info{};
            if (!dladdr(&moduleAnchor, &info) || !info.dli_fname)
                throw std::runtime_error("Cannot locate ImageProcess_LYJ");
            const auto dir = std::filesystem::absolute(info.dli_fname).parent_path();
            if (std::filesystem::is_directory(dir / "aliked")) return dir / "aliked";
            return dir.parent_path() / "bin" / "aliked";
#endif
        }

        struct CachedFrame
        {
            lgvk::Buffer descriptors;
            std::vector<Ray> rays;
            uint32_t count = 0;
            size_t last_use = 0;
        };

        struct RelativePose
        {
            Eigen::Matrix3f rotation;
            Ray translation;

            bool load(const COMMON_LYJ::Pose3D& a, const COMMON_LYJ::Pose3D& b)
            {
                const Eigen::Matrix3d r = b.getR() * a.getR().transpose();
                const Eigen::Vector3d t = b.gett() - r * a.gett();
                if (!r.allFinite() || !t.allFinite() || t.norm() < 1e-7 ||
                    std::abs(r.determinant() - 1.) > 1e-3 ||
                    (r.transpose() * r - Eigen::Matrix3d::Identity()).norm() > 1e-3)
                    return false;
                rotation = r.cast<float>();
                translation = t.normalized().cast<float>();
                return true;
            }

            bool supported(const CachedFrame& a, const CachedFrame& b,
                           const std::vector<LgvkMatch>& probe, int count) const
            {
                int good = 0;
                for (int i = 0; i < count; ++i)
                {
                    const auto& m = probe[i];
                    const Ray normal = translation.cross(rotation * a.rays[m.first]);
                    if (normal.squaredNorm() > 1e-8f &&
                        std::abs(normal.dot(b.rays[m.second])) <= std::sin(band) * normal.norm())
                        ++good;
                }
                return good >= 12 && good * 4 >= count * 3;
            }

            // Around the baseline, a plane has an azimuth modulo pi. For b2
            // the allowed |sin(delta)| is sin(band) / |t cross b2|. Sorting
            // by azimuth lets the GPU skip entire disjoint descriptor tiles.
            void appendBands(const std::vector<Ray>& rays, bool second,
                             std::vector<lgvk::Vec4>& out) const
            {
                Ray u = translation.unitOrthogonal();
                Ray v = translation.cross(u);
                if (!second)
                {
                    u = rotation.transpose() * u;
                    v = rotation.transpose() * v;
                }
                size_t start = out.size();
                for (size_t i = 0; i < rays.size(); ++i)
                {
                    float x = rays[i].dot(u), y = rays[i].dot(v);
                    float rho = std::sqrt(x * x + y * y);
                    float angle = std::atan2(y, x);
                    if (angle < 0) angle += pi;
                    float radius = 0;
                    if (rho < 1e-5f) radius = pi;
                    else if (second) radius = std::asin(std::min(1.f, std::sin(band) / rho));
                    out.push_back({angle, radius, float(i), 0});
                }
                std::sort(out.begin() + start, out.end(),
                          [](auto a, auto b) { return a.x < b.x || (a.x == b.x && a.z < b.z); });
                for (size_t i = start; i < out.size(); ++i)
                {
                    auto& tile = out[start + (i - start) / 32 * 32];
                    tile.w = std::max(tile.w, out[i].y);
                }
            }
        };
    }

    struct AlikedFeatureMatcher::Impl
    {
        Options options;
        std::unique_ptr<LgvkAliked, decltype(&lgvk_destroy_aliked)> extractor{nullptr, lgvk_destroy_aliked};
        std::vector<float> xy, scores;
        std::vector<unsigned char> image_bytes;

        explicit Impl(const Options& opts) : options(opts)
        {
            if ((opts.dimensions != 64 && opts.dimensions != 128) ||
                opts.max_points <= 0 || opts.max_points > int(lgvk::maxPoints) ||
                !std::isfinite(opts.min_score) || !std::isfinite(opts.min_cosine))
                throw std::invalid_argument("Invalid ALIKED options");
            if (options.model_directory.empty()) options.model_directory = assetDirectory();
        }
    };

    AlikedFeatureMatcher::AlikedFeatureMatcher(const Options& options)
        : impl_(std::make_unique<Impl>(options)) {}
    AlikedFeatureMatcher::~AlikedFeatureMatcher() = default;

    void AlikedFeatureMatcher::extract(FrameDataTex& frame)
    {
        auto& state = *impl_;
        const auto& options = state.options;
        if (!state.extractor)
        {
            state.extractor.reset(lgvk_create_aliked(options.model_directory.u8string().c_str(),
                                                     options.dimensions));
            if (!state.extractor) throw std::runtime_error(lgvk_aliked_error());
            state.xy.resize(2 * options.max_points);
            state.scores.resize(options.max_points);
            std::cout << "[ALIKED] " << lgvk_aliked_device(state.extractor.get())
                      << ", dimensions=" << options.dimensions << ", max_points=" << options.max_points << "\n";
        }
        int width = 0;
        int height = 0;
        int channels = 0;
        auto& bytes = state.image_bytes;
        if (!frame.comImg || !frame.comImg->decompress(bytes, width, height, channels) ||
            bytes.empty() || width <= 0 || height <= 0 || (channels != 1 && channels != 3))
            throw std::runtime_error("Missing image for frame " + std::to_string(frame.id));
        // CompressedImage::decompress yields RGB (or grayscale) directly. Keep
        // that layout for ALIKED and avoid RGB -> BGR -> RGB conversions.
        LgvkImage input{bytes.data(), uint32_t(width), uint32_t(height),
                        uint32_t(channels), uint32_t(static_cast<size_t>(width) * channels)};
        cv::Mat desc(options.max_points, options.dimensions, CV_32F);
        int count = lgvk_aliked_extract(state.extractor.get(), input, options.max_points, options.min_score,
                                       state.xy.data(), desc.ptr<float>(), state.scores.data());
        if (count < 0) throw std::runtime_error(lgvk_aliked_error());
        std::vector<cv::KeyPoint> points;
        points.reserve(count);
        // Pixels outside the invertible fisheye domain have no bearing.
        // Keep valid rows aligned so one bad pixel cannot disable pose guidance.
        const bool fisheye = frame.cam && frame.cam->getType() == COMMON_LYJ::FISHEYE;
        for (int i = 0; i < count; ++i)
        {
            const float x = state.xy[2*i], y = state.xy[2*i+1];
            if (fisheye)
            {
                Eigen::Vector3d ray;
                frame.cam->image2Ray(x, y, ray);
                if (!ray.allFinite() || ray.squaredNorm() < 1e-16) continue;
            }
            const int row = static_cast<int>(points.size());
            if (row != i) desc.row(i).copyTo(desc.row(row));
            points.emplace_back(x, y, 1.f, -1.f, state.scores[i]);
        }
        count = static_cast<int>(points.size());
        frame.orbKeypoints = std::move(points);
        frame.orbDescriptors = desc.rowRange(0, count);
        frame.keypoint_to_landmark.assign(count, -1);
        frame.keypointDepths.assign(count, 0.f);
        frame.fIds.assign(count, -1);
    }

    void AlikedFeatureMatcher::matchPairs(
        const std::vector<FrameDataTexAbr*>& frames, const std::vector<COMMON_LYJ::Pose3D>& poses,
        std::vector<MatchDataTex>& pairs, const Verify& verify,
        const std::function<bool()>& should_stop)
    {
        const auto& options = impl_->options;
        if (pairs.empty()) return;
        lgvk::Compute gpu(options.model_directory, lgvk::Model::Guided);
        const bool use_prior = options.guided && poses.size() == frames.size();
        const uint32_t groups = options.dimensions / 4;
        std::unordered_map<uint32_t, CachedFrame> cache;
        std::vector<LgvkMatch> matches(lgvk::maxPoints);
        std::vector<lgvk::Vec4> bands;
        std::vector<double> times;
        std::vector<size_t> guided;
        size_t uploads = 0;
        // The bounded LRU keeps both operands resident even on dense pair graphs.
        auto cacheFrame = [&](uint32_t id, size_t step) -> const CachedFrame& {
            auto found = cache.find(id);
            if (found != cache.end())
            {
                found->second.last_use = step;
                return found->second;
            }
            if (cache.size() >= 64)
            {
                auto oldest = std::min_element(cache.begin(), cache.end(), [](const auto& a, const auto& b) {
                    return a.second.last_use < b.second.last_use;
                });
                cache.erase(oldest);
            }
            const auto* frame = static_cast<const FrameDataTex*>(frames.at(id));
            if (!frame) throw std::invalid_argument("Missing ALIKED frame");
            const auto& desc = frame->orbDescriptors;
            CachedFrame item;
            item.last_use = step;
            if (desc.rows < 0 || desc.rows > int(lgvk::maxPoints) ||
                size_t(desc.rows) != frame->orbKeypoints.size() ||
                (desc.rows && (desc.cols != options.dimensions || desc.type() != CV_32F)))
                throw std::invalid_argument("ALIKED descriptor mismatch in frame " + std::to_string(id));
            item.count = uint32_t(desc.rows);
            if (item.count)
            {
                const auto contiguous = desc.isContinuous() ? desc : desc.clone();
                item.descriptors = gpu.uploadBuffer(contiguous.data, contiguous.total() * sizeof(float));
                ++uploads;
            }
            if (use_prior && frame->cam)
            {
                item.rays.reserve(item.count);
                for (const auto& point : frame->orbKeypoints)
                {
                    Eigen::Vector3d ray;
                    frame->cam->image2Ray(point.pt.x, point.pt.y, ray);
                    if (!ray.allFinite() || ray.norm() < 1e-8)
                    {
                        item.rays.clear();
                        break;
                    }
                    item.rays.push_back(ray.normalized().cast<float>());
                }
            }
            return cache.emplace(id, std::move(item)).first->second;
        };

        size_t step = 0;
        auto matchPair = [&](size_t i, bool allow_prior) {
            auto& pair = pairs[i];
            ++step;
            uint32_t id1, id2;
            MatchDataAbr::uint64toTwoUint32(pair.id, id1, id2);
            const auto& a = cacheFrame(id1, step);
            const auto& b = cacheFrame(id2, step);
            pair.orbMatches.clear();
            pair.orbMatchInliers.clear();
            pair.orbMatchInlierCount = 0;
            pair.orbInitialCandidate = {};
            if (!a.count || !b.count) return;

            auto start = Clock::now();
            auto search = [&](uint32_t rows, const lgvk::Vec4* limits) {
                return lgvk::matchSparse(gpu, rows, b.count, options.min_cosine, matches.data(),
                                         nullptr, nullptr, &a.descriptors, &b.descriptors, groups, limits);
            };
            bands.clear();
            RelativePose pose;
            if (allow_prior && !a.rays.empty() && !b.rays.empty() && std::min(a.count, b.count) >= 80 &&
                pose.load(poses[id1], poses[id2]))
            {
                // Independently test the prior on a small unrestricted matching problem.
                int probe_count = search(32, nullptr);
                if (pose.supported(a, b, matches, probe_count))
                {
                    bands.reserve(a.count + b.count);
                    pose.appendBands(a.rays, false, bands);
                    pose.appendBands(b.rays, true, bands);
                }
            }
            int count = search(a.count, bands.empty() ? nullptr : bands.data());
            if (!bands.empty())
            {
                if (count < 80) count = search(a.count, nullptr);
                else guided.push_back(i);
            }
            pair.orbMatches.reserve(count);
            for (int k = 0; k < count; ++k)
            {
                const auto& m = matches[k];
                pair.orbMatches.emplace_back(int(m.first), int(m.second), std::max(0.f, 1.f - m.score));
            }
            if (!bands.empty())
                std::sort(pair.orbMatches.begin(), pair.orbMatches.end(),
                          [](const auto& l, const auto& r) { return l.queryIdx < r.queryIdx; });
            times.push_back(std::chrono::duration<double, std::milli>(Clock::now() - start).count());
        };
        const auto match_loop_start = Clock::now();
        for (size_t i = 0; i < pairs.size(); ++i)
        {
            if (should_stop && should_stop()) return;
            matchPair(i, use_prior);
        }
        const double match_loop_ms = std::chrono::duration<double, std::milli>(Clock::now() - match_loop_start).count();

        size_t retries = 0;
        double verify_ms = 0.0;
        double retry_match_ms = 0.0;
        if (verify)
        {
            std::vector<MatchDataTexAbr*> pending;
            pending.reserve(pairs.size());
            for (auto& pair : pairs) pending.push_back(&pair);
            auto verify_start = Clock::now();
            verify(pending);
            verify_ms += std::chrono::duration<double, std::milli>(Clock::now() - verify_start).count();
            pending.clear();
            // A plausible prior can still remove the few high-parallax observations.
            auto retry_start = Clock::now();
            for (size_t i : guided)
            {
                if (should_stop && should_stop()) return;
                if (pairs[i].orbInitialCandidate.valid) continue;
                matchPair(i, false);
                pending.push_back(&pairs[i]);
            }
            retry_match_ms = std::chrono::duration<double, std::milli>(Clock::now() - retry_start).count();
            retries = pending.size();
            if (retries) {
                auto verify2_start = Clock::now();
                verify(pending);
                verify_ms += std::chrono::duration<double, std::milli>(Clock::now() - verify2_start).count();
            }
        }
        std::sort(times.begin(), times.end());
        double match_sum_ms = 0.0;
        for (double value : times) match_sum_ms += value;
        std::cout << "[ALIKED] pairs=" << pairs.size() << ", guided=" << guided.size()
                  << ", retries=" << retries << ", uploads=" << uploads << ", median match ms="
                  << (times.empty() ? 0.0 : times[times.size()/2])
                  << ", match_loop_ms=" << match_loop_ms
                  << ", match_sum_ms=" << match_sum_ms
                  << ", verify_ms=" << verify_ms
                  << ", retry_ms=" << retry_match_ms << "\n";
    }
}
#endif
