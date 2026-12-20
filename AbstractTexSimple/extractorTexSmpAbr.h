#pragma once

#include "dataTexSmpAbr.h"
#include "Abstract/extractorAbr.h"

namespace SLAM_LYJ_Abstract
{

	class ExtractorTexSmpAbr : public ExtractorAbr
	{
	public:
		ExtractorTexSmpAbr() {};
		virtual void extractTexSmp(FrameDataTexSmpAbr* _frame) = 0;


	protected:


	private:
		void extract(FrameDataAbr* _frame)override
		{
			FrameDataTexSmpAbr* frame = static_cast<FrameDataTexSmpAbr*>(_frame);
			extractTexSmp(frame);
		}
	};


}
