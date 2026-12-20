#include "ImageCommon/TexCorrespondGraph.h"

#include <algorithm>
#include <queue>
#include <unordered_set>

using namespace SLAM_LYJ_Tex;

namespace COMMON_LYJ
{
	void CorrespondImage::compress()
	{
		compressCorrPoints_.compress(corrPoints_);
		corrNum_ = 0;
		for (const auto& corrPoints : corrPoints_)
		{
			corrNum_ += static_cast<uint32_t>(corrPoints.size());
		}
		corrPoints_.clear();
		bCompressed_ = true;
	}

	CorrespondPoint* CorrespondImage::getCorrespondPoint(uint32_t pointId, int& corrNum)
	{
		corrNum = 0;
		if (bCompressed_)
		{
			if (compressCorrPoints_.empty() || pointId >= static_cast<uint32_t>(compressCorrPoints_.dataSize()))
			{
				return nullptr;
			}
			corrNum = compressCorrPoints_.subSize(pointId);
			return corrNum > 0 ? compressCorrPoints_.subDataPtr(pointId) : nullptr;
		}
		if (pointId >= corrPoints_.size())
		{
			return nullptr;
		}
		corrNum = static_cast<int>(corrPoints_[pointId].size());
		return corrNum > 0 ? corrPoints_[pointId].data() : nullptr;
	}

	const CorrespondPoint* CorrespondImage::getCorrespondPoint(uint32_t pointId, int& corrNum) const
	{
		corrNum = 0;
		if (bCompressed_)
		{
			if (compressCorrPoints_.empty() || pointId >= static_cast<uint32_t>(compressCorrPoints_.dataSize()))
			{
				return nullptr;
			}
			corrNum = compressCorrPoints_.subSize(pointId);
			return corrNum > 0 ? compressCorrPoints_.subDataPtr(pointId) : nullptr;
		}
		if (pointId >= corrPoints_.size())
		{
			return nullptr;
		}
		corrNum = static_cast<int>(corrPoints_[pointId].size());
		return corrNum > 0 ? corrPoints_[pointId].data() : nullptr;
	}

	CorrespondGraph::CorrespondGraph()
	{
	}

	CorrespondGraph::~CorrespondGraph()
	{
	}

	uint64_t CorrespondGraph::makeMatchKey(uint32_t id1, uint32_t id2)
	{
		uint64_t key = 0;
		SLAM_LYJ_Abstract::MatchDataAbr::twoUint32toUint64(std::min(id1, id2), std::max(id1, id2), key);
		return key;
	}

	void CorrespondGraph::clear()
	{
		imageDatas_.clear();
		matchDatas_.clear();
		correspondDatas_.clear();
	}

	bool CorrespondGraph::generate(const std::vector<FrameDataTex>& frames,
		const std::vector<MatchDataTex>& matches)
	{
		clear();
		if (frames.empty() || matches.empty())
		{
			return false;
		}

		imageDatas_.resize(frames.size(), nullptr);
		for (size_t i = 0; i < frames.size(); ++i)
		{
			imageDatas_[i] = &frames[i];
		}

		for (const MatchDataTex& match : matches)
		{
			if (match.orbMatches.empty() || match.orbMatchInlierCount <= 0)
			{
				continue;
			}

			uint32_t id1 = 0;
			uint32_t id2 = 0;
			SLAM_LYJ_Abstract::MatchDataAbr::uint64toTwoUint32(match.id, id1, id2);
			if (id1 >= frames.size() || id2 >= frames.size())
			{
				continue;
			}
			matchDatas_[makeMatchKey(id1, id2)] = &match;

			auto& corrImage1 = correspondDatas_[id1];
			if (!corrImage1)
			{
				corrImage1 = std::make_shared<CorrespondImage>();
				corrImage1->corrPoints_.resize(frames[id1].orbKeypoints.size());
				corrImage1->bAdd2MapPoints.assign(frames[id1].orbKeypoints.size(), false);
			}

			auto& corrImage2 = correspondDatas_[id2];
			if (!corrImage2)
			{
				corrImage2 = std::make_shared<CorrespondImage>();
				corrImage2->corrPoints_.resize(frames[id2].orbKeypoints.size());
				corrImage2->bAdd2MapPoints.assign(frames[id2].orbKeypoints.size(), false);
			}

			for (int matchIndex = 0; matchIndex < static_cast<int>(match.orbMatches.size()); ++matchIndex)
			{
				if (!match.orbMatchInliers.empty() &&
					(matchIndex >= static_cast<int>(match.orbMatchInliers.size()) ||
						match.orbMatchInliers[matchIndex] == 0))
				{
					continue;
				}

				const cv::DMatch& corr = match.orbMatches[matchIndex];
				if (corr.queryIdx < 0 || corr.queryIdx >= static_cast<int>(corrImage1->corrPoints_.size()) ||
					corr.trainIdx < 0 || corr.trainIdx >= static_cast<int>(corrImage2->corrPoints_.size()))
				{
					continue;
				}

				corrImage1->corrPoints_[corr.queryIdx].emplace_back(id2, static_cast<uint32_t>(corr.trainIdx));
				corrImage2->corrPoints_[corr.trainIdx].emplace_back(id1, static_cast<uint32_t>(corr.queryIdx));
				++corrImage1->corrNum_;
				++corrImage2->corrNum_;
			}
		}

		return !correspondDatas_.empty();
	}

	bool CorrespondGraph::compress()
	{
		if (correspondDatas_.empty())
		{
			return false;
		}
		for (auto& correspondData : correspondDatas_)
		{
			if (correspondData.second)
			{
				correspondData.second->compress();
			}
		}
		return true;
	}

	bool CorrespondGraph::existImage(uint32_t id) const
	{
		return id < imageDatas_.size() && imageDatas_[id] != nullptr;
	}

	bool CorrespondGraph::existMatch(uint32_t id1, uint32_t id2) const
	{
		return matchDatas_.count(makeMatchKey(id1, id2)) > 0;
	}

	const FrameDataTex* CorrespondGraph::getImage(uint32_t id) const
	{
		return existImage(id) ? imageDatas_[id] : nullptr;
	}

	const MatchDataTex* CorrespondGraph::getMatches(uint32_t id1, uint32_t id2) const
	{
		const auto iter = matchDatas_.find(makeMatchKey(id1, id2));
		return iter == matchDatas_.end() ? nullptr : iter->second;
	}

	std::shared_ptr<CorrespondImage> CorrespondGraph::getCorresponds(uint32_t id)
	{
		const auto iter = correspondDatas_.find(id);
		return iter == correspondDatas_.end() ? nullptr : iter->second;
	}

	std::shared_ptr<const CorrespondImage> CorrespondGraph::getCorresponds(uint32_t id) const
	{
		const auto iter = correspondDatas_.find(id);
		return iter == correspondDatas_.end() ? nullptr : iter->second;
	}

	CorrespondPoint* CorrespondGraph::getCorrespondPoint(uint32_t imageId, uint32_t pointId, int& corrNum)
	{
		corrNum = 0;
		auto corresponds = getCorresponds(imageId);
		return corresponds ? corresponds->getCorrespondPoint(pointId, corrNum) : nullptr;
	}

	const CorrespondPoint* CorrespondGraph::getCorrespondPoint(uint32_t imageId, uint32_t pointId, int& corrNum) const
	{
		corrNum = 0;
		auto corresponds = getCorresponds(imageId);
		return corresponds ? corresponds->getCorrespondPoint(pointId, corrNum) : nullptr;
	}

	void CorrespondGraph::getCorrespondPoint(uint32_t imageId, uint32_t pointId, std::vector<CorrespondPoint>& corrPoints, int turn) const
	{
		corrPoints.clear();
		if (turn <= 0)
		{
			return;
		}

		std::queue<uint64_t> queue;
		std::unordered_set<uint64_t> visited;
		const uint64_t rootKey = (static_cast<uint64_t>(imageId) << 32) | pointId;
		queue.push(rootKey);
		visited.insert(rootKey);

		while (turn-- > 0 && !queue.empty())
		{
			const int levelSize = static_cast<int>(queue.size());
			for (int i = 0; i < levelSize; ++i)
			{
				const uint64_t key = queue.front();
				queue.pop();
				const uint32_t currentImageId = static_cast<uint32_t>(key >> 32);
				const uint32_t currentPointId = static_cast<uint32_t>(key & 0xFFFFFFFFu);
				int corrNum = 0;
				const CorrespondPoint* correspondPtr = getCorrespondPoint(currentImageId, currentPointId, corrNum);
				for (int corrIndex = 0; corrIndex < corrNum; ++corrIndex)
				{
					const uint64_t corrKey = (static_cast<uint64_t>(correspondPtr[corrIndex].imageId_) << 32) | correspondPtr[corrIndex].pointId_;
					if (!visited.insert(corrKey).second)
					{
						continue;
					}
					queue.push(corrKey);
					corrPoints.push_back(correspondPtr[corrIndex]);
				}
			}
		}
	}

	void CorrespondGraph::setCorrPoint2MapPoint(uint32_t imageId, uint32_t pointId)
	{
		auto corresponds = getCorresponds(imageId);
		if (!corresponds || pointId >= corresponds->bAdd2MapPoints.size())
		{
			return;
		}
		corresponds->bAdd2MapPoints[pointId] = true;
	}

	bool CorrespondGraph::isCorrPoint2MapPoint(uint32_t imageId, uint32_t pointId) const
	{
		auto corresponds = getCorresponds(imageId);
		return corresponds && pointId < corresponds->bAdd2MapPoints.size() && corresponds->bAdd2MapPoints[pointId];
	}
}
