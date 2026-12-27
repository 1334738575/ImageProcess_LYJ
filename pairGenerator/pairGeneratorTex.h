#pragma once

#include "ImageCommon/dataTex.h"
#include "AbstractTex/pairGeneratorTexAbr.h"

#include <memory>
#include <string>
#include <vector>

using namespace SLAM_LYJ_Abstract;
namespace SLAM_LYJ_Tex
{
	class PairGeneratorTex : public PairGeneratorTexAbr
	{
	public:

		struct Option
		{
			//sequence
			int nnSeq = 50;
			// Back-to-back rig cameras generally have no useful temporal overlap.
			// Their trajectories are coupled by the calibrated rig extrinsic.
			bool matchCrossCameraTemporal = false;

			//overlap
			int nnOL = -1;
			float olTh = 0;

			// DBoW3 only filters non-sequential candidates introduced by mesh overlap.
			bool enableDbowFilter = true;
			float dbowMinScore = 0.02f;
			std::string dbowVocabularyPath;
			int dbowBranchingFactor = 9;
			int dbowDepthLevels = 3;
			int dbowTrainingDescriptorsPerFrame = 1000;
			int dbowMaxTrainingDescriptors = 100000;

			//visible face based pairing
			float keyframeNewFaceRatio = 0.2f;
			float pairOverlapRatio = 0.5f;
			// Maximum number of match pairs one image may have (0 = unlimited).
			// Visible-face candidates above the overlap threshold are added in
			// descending overlap order while both endpoints stay under the cap.
			int maxPairsPerFrame = 0;
			float meshSimplifyRatio = 0.5f;
			bool useVisibleFacePairing = false;
		};

		explicit PairGeneratorTex(COMMON_LYJ::ThreadPool* _parallel = nullptr);
		PairGeneratorTex(Option _opt, COMMON_LYJ::ThreadPool* _parallel = nullptr);
		~PairGeneratorTex();

		void generatePairsTex(const std::vector<FrameDataTexAbr*>& _frameDatas, std::vector<std::vector<bool>>& _pairDatas) override;

	private:

		bool tobePairTex(FrameDataTexAbr* _frame1, FrameDataTexAbr* _frame2) override;

		void getNearFramesTex(unsigned int _id, const std::vector<FrameDataTexAbr*>& _frameDatas, std::vector<unsigned int>& _nearFrames) override;

	protected:
		static float boundingBoxOverlapRatio(const WorldBoundingBox& _box1, const WorldBoundingBox& _box2);
		void prepareBoundingBoxes(const std::vector<FrameDataTexAbr*>& _frameDatas);
		void prepareDbow(const std::vector<FrameDataTexAbr*>& _frameDatas);
		void reportDbowStats() const;

		struct DbowState;
		struct DbowFrameStats
		{
			int candidates = 0;
			int accepted = 0;
			int rejected = 0;
			int unavailable = 0;
			double minScore = 1.0;
			double maxScore = 0.0;
		};

		Option opt_;
		std::vector<WorldBoundingBox> boundingBoxes_;
		std::unique_ptr<DbowState> dbowState_;
		std::vector<DbowFrameStats> dbowFrameStats_;
	};

}
