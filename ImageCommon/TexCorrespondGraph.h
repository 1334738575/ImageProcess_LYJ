#ifndef IMAGEPROCESS_LYJ_TEX_CORRESPOND_GRAPH_H
#define IMAGEPROCESS_LYJ_TEX_CORRESPOND_GRAPH_H

#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>

#include "common/CommonAlgorithm.h"
#include "ImageCommon/dataTex.h"

namespace COMMON_LYJ
{
	struct CorrespondPoint
	{
		CorrespondPoint() = default;
		CorrespondPoint(uint32_t imageId, uint32_t pointId)
			: imageId_(imageId), pointId_(pointId)
		{
		}

		uint32_t imageId_ = UINT32_MAX;
		uint32_t pointId_ = UINT32_MAX;
	};

	struct CorrespondImage
	{
		std::vector<std::vector<CorrespondPoint>> corrPoints_;
		std::vector<bool> bAdd2MapPoints;
		uint32_t corrNum_ = 0;
		COMMON_LYJ::CompressVV2V<CorrespondPoint> compressCorrPoints_;
		bool bCompressed_ = false;

		bool isCompressed() const { return bCompressed_; }
		void compress();
		CorrespondPoint* getCorrespondPoint(uint32_t pointId, int& corrNum);
		const CorrespondPoint* getCorrespondPoint(uint32_t pointId, int& corrNum) const;
	};

	class CorrespondGraph
	{
	public:
		CorrespondGraph();
		~CorrespondGraph();

		bool generate(const std::vector<SLAM_LYJ_Tex::FrameDataTex>& frames,
			const std::vector<SLAM_LYJ_Tex::MatchDataTex>& matches);
		void clear();
		bool compress();

		bool existImage(uint32_t id) const;
		bool existMatch(uint32_t id1, uint32_t id2) const;
		const SLAM_LYJ_Tex::FrameDataTex* getImage(uint32_t id) const;
		const SLAM_LYJ_Tex::MatchDataTex* getMatches(uint32_t id1, uint32_t id2) const;
		std::shared_ptr<CorrespondImage> getCorresponds(uint32_t id);
		std::shared_ptr<const CorrespondImage> getCorresponds(uint32_t id) const;
		CorrespondPoint* getCorrespondPoint(uint32_t imageId, uint32_t pointId, int& corrNum);
		const CorrespondPoint* getCorrespondPoint(uint32_t imageId, uint32_t pointId, int& corrNum) const;
		void getCorrespondPoint(uint32_t imageId, uint32_t pointId, std::vector<CorrespondPoint>& corrPoints, int turn = 1) const;
		void setCorrPoint2MapPoint(uint32_t imageId, uint32_t pointId);
		bool isCorrPoint2MapPoint(uint32_t imageId, uint32_t pointId) const;

		const std::unordered_map<uint32_t, std::shared_ptr<CorrespondImage>>& getCorrespondDatas() const { return correspondDatas_; }

	private:
		static uint64_t makeMatchKey(uint32_t id1, uint32_t id2);

	private:
		std::vector<const SLAM_LYJ_Tex::FrameDataTex*> imageDatas_;
		std::unordered_map<uint64_t, const SLAM_LYJ_Tex::MatchDataTex*> matchDatas_;
		std::unordered_map<uint32_t, std::shared_ptr<CorrespondImage>> correspondDatas_;
	};
}

#endif
