#pragma once


#include "dataTexSmpAbr.h"
#include "Abstract/pairGeneratorAbr.h"



namespace SLAM_LYJ_Abstract
{
	class PairGeneratorTexSmpAbr : public PairGeneratorAbr
	{
	public:
		PairGeneratorTexSmpAbr() {}

		virtual void generatePairsTexSmp(const std::vector<FrameDataTexSmpAbr*>& _frameDatas, std::vector<std::vector<bool>>& _pairDatas)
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
		virtual bool tobePairTexSmp(FrameDataTexSmpAbr* _frame1, FrameDataTexSmpAbr* _frame2) = 0;
		virtual void getNearFramesTexSmp(unsigned int _id, const std::vector<FrameDataTexSmpAbr*>& _frameDatas, std::vector<unsigned int>& _nearFrames) = 0;


	private:
		bool tobePair(FrameDataAbr* _frame1, FrameDataAbr* _frame2) override
		{
			FrameDataTexSmpAbr* frame1 = static_cast<FrameDataTexSmpAbr*>(_frame1);
			FrameDataTexSmpAbr* frame2 = static_cast<FrameDataTexSmpAbr*>(_frame2);
			return tobePairTexSmp(frame1, frame2);
		}
		void getNearFrames(unsigned int _id, const std::vector<FrameDataAbr*>& _frameDatas, std::vector<unsigned int>& _nearFrames) override
		{
			int fSz = _frameDatas.size();
			std::vector<FrameDataTexSmpAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataTexSmpAbr*>(_frameDatas[i]);
			}
			getNearFramesTexSmp(_id, frameDatas, _nearFrames);
		}
	};



}
