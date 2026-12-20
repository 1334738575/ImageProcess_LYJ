#pragma once

#include "dataAbr.h"

namespace SLAM_LYJ_Abstract
{

	class ExtractorAbr
	{
	public:
		ExtractorAbr() {};
		virtual ~ExtractorAbr() = default;

		virtual void extract(FrameDataAbr* _frame) = 0;

	protected:
	};


}
