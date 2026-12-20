#pragma once


#include "dataAbr.h"



namespace SLAM_LYJ_Abstract
{
	class PairGeneratorAbr
	{
	public:
		PairGeneratorAbr() {}
		virtual ~PairGeneratorAbr() = default;

		virtual void generatePairs(const std::vector<FrameDataAbr*>& _frameDatas, std::vector<std::vector<bool>>& _pairDatas)
		{
			if (_pairDatas.size() != _frameDatas.size() || _pairDatas.empty() || _frameDatas.empty() || _pairDatas[0].size() != _frameDatas.size())
				return;
			unsigned int frameSz = _frameDatas.size();
			std::vector<unsigned int> nearFrames;
			for (unsigned int i = 0; i < frameSz; ++i)
			{
				getNearFrames(i, _frameDatas, nearFrames);
				if (nearFrames.empty())
					continue;
				for (size_t j = 0; j < nearFrames.size(); ++j)
				{
					if (tobePair(_frameDatas[i], _frameDatas[nearFrames[j]]))
						_pairDatas[i][nearFrames[j]] = true;
				}
			}
		};
	protected:
		virtual bool tobePair(FrameDataAbr* _frame1, FrameDataAbr* _frame2) = 0;
		virtual void getNearFrames(unsigned int _id, const std::vector<FrameDataAbr*>& _frameDatas, std::vector<unsigned int>& _nearFrames) = 0;

	};



}
