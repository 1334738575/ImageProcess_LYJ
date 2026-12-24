#pragma once

#include "ImageCommon/dataTex.h"
#include <filesystem>
#include <memory>
#include <functional>

namespace SLAM_LYJ_Tex
{
    // One instance per processing thread. The caller owns the input images,
    // calibration and features. A matching pass owns its GPU cache.
    class AlikedFeatureMatcher
    {
    public:
        struct Options
        {
            int dimensions = 64; // T16 = 64, N16 = 128
            int max_points = 4096;
            float min_score = 0.01f;
            float min_cosine = 0.82f;
            bool guided = true;
            std::filesystem::path model_directory; // defaults to the SDK bin/aliked directory
        };

        explicit AlikedFeatureMatcher(const Options& options);
        ~AlikedFeatureMatcher();

        void extract(FrameDataTex& frame);
        // An optional geometry check sets orbInitialCandidate.valid. Failed
        // guided pairs get one global search while the cache is still resident.
        using Verify = std::function<void(std::vector<SLAM_LYJ_Abstract::MatchDataTexAbr*>&)>;
        void matchPairs(const std::vector<SLAM_LYJ_Abstract::FrameDataTexAbr*>& frames,
                        const std::vector<COMMON_LYJ::Pose3D>& prior_tcws,
                        std::vector<MatchDataTex>& pairs, const Verify& verify = {},
                        const std::function<bool()>& should_stop = {});

    private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };
}
