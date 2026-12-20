#pragma once


#include "dataAbr.h"



namespace SLAM_LYJ_Abstract
{

	class MatcherAbr
	{
	public:
		MatcherAbr() {}
		virtual ~MatcherAbr() = default;

		virtual int match(FrameDataAbr* _frame1, FrameDataAbr* _frame2, MatchDataAbr* _result) = 0;

	protected:
	};



}
