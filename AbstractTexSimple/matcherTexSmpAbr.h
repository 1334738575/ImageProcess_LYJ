#pragma once


#include "dataTexSmpAbr.h"
#include "Abstract/matcherAbr.h"



namespace SLAM_LYJ_Abstract
{

	class MatcherTexSmpAbr : public MatcherAbr
	{
	public:
		MatcherTexSmpAbr() {}

		virtual int matchTexSmp(FrameDataTexSmpAbr* _frame1, FrameDataTexSmpAbr* _frame2, MatchDataTexSmpAbr* _result) = 0;

	protected:


	private:
		int match(FrameDataAbr* _frame1, FrameDataAbr* _frame2, MatchDataAbr* _result) override
		{
			FrameDataTexSmpAbr* frame1 = static_cast<FrameDataTexSmpAbr*>(_frame1);
			FrameDataTexSmpAbr* frame2 = static_cast<FrameDataTexSmpAbr*>(_frame2);
			MatchDataTexSmpAbr* result = static_cast<MatchDataTexSmpAbr*>(_result);
			return matchTexSmp(frame1, frame2, result);
		}
	};



}
