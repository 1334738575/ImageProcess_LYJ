#pragma once


#include "dataTexAbr.h"
#include "Abstract/matcherAbr.h"



namespace SLAM_LYJ_Abstract
{

	class MatcherTexAbr : public MatcherAbr
	{
	public:
		MatcherTexAbr() {}

		virtual int matchTex(FrameDataTexAbr* _frame1, FrameDataTexAbr* _frame2, MatchDataTexAbr* _result) = 0;

	protected:


	private:
		int match(FrameDataAbr* _frame1, FrameDataAbr* _frame2, MatchDataAbr* _result) override
		{
			FrameDataTexAbr* frame1 = static_cast<FrameDataTexAbr*>(_frame1);
			FrameDataTexAbr* frame2 = static_cast<FrameDataTexAbr*>(_frame2);
			MatchDataTexAbr* result = static_cast<MatchDataTexAbr*>(_result);
			return matchTex(frame1, frame2, result);
		}
	};



}
