#pragma once


#include "dataTexAbr.h"
#include "Abstract/pairGeneratorAbr.h"



namespace SLAM_LYJ_Abstract
{
	class PairGeneratorTexAbr : public PairGeneratorAbr
	{
	public:
		PairGeneratorTexAbr(COMMON_LYJ::ThreadPool* _parallel = nullptr)
			:parallel_(_parallel){}

		virtual void generatePairsTex(const std::vector<FrameDataTexAbr*>& _frameDatas, std::vector<std::vector<bool>>& _pairDatas)
		{
			int fSz = _frameDatas.size();
			std::vector<FrameDataAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataAbr*>(_frameDatas[i]);
			}
			generatePairs(frameDatas, _pairDatas);
		};
	protected:
		virtual bool tobePairTex(FrameDataTexAbr* _frame1, FrameDataTexAbr* _frame2) = 0;
		virtual void getNearFramesTex(unsigned int _id, const std::vector<FrameDataTexAbr*>& _frameDatas, std::vector<unsigned int>& _nearFrames) = 0;

		COMMON_LYJ::ThreadPool* parallel_ = nullptr;

	private:
		void generatePairs(const std::vector<FrameDataAbr*>& _frameDatas, std::vector<std::vector<bool>>& _pairDatas) override
		{
			if (_pairDatas.size() != _frameDatas.size() || _pairDatas.empty() || _frameDatas.empty() || _pairDatas[0].size() != _frameDatas.size())
				return;
			unsigned int frameSz = _frameDatas.size();
			auto funcFind = [&](uint64_t _s, uint64_t _e)
			{
				std::vector<unsigned int> nearFrames;
				for (unsigned int i = _s; i < _e; ++i)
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
			if (parallel_)
				parallel_->process(funcFind, 0, frameSz);
			else
				funcFind(0, frameSz);
		};
		bool tobePair(FrameDataAbr* _frame1, FrameDataAbr* _frame2) override
		{
			FrameDataTexAbr* frame1 = static_cast<FrameDataTexAbr*>(_frame1);
			FrameDataTexAbr* frame2 = static_cast<FrameDataTexAbr*>(_frame2);
			return tobePairTex(frame1, frame2);
		}
		void getNearFrames(unsigned int _id, const std::vector<FrameDataAbr*>& _frameDatas, std::vector<unsigned int>& _nearFrames) override
		{
			int fSz = _frameDatas.size();
			std::vector<FrameDataTexAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataTexAbr*>(_frameDatas[i]);
			}
			getNearFramesTex(_id, frameDatas, _nearFrames);
		}
	};



}
