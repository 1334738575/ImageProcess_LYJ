#pragma once

#include "dataTexAbr.h"
#include "Abstract/extractorAbr.h"

namespace SLAM_LYJ_Abstract
{

	class ExtractorTexAbr : public ExtractorAbr
	{
	public:
		ExtractorTexAbr() {};
		virtual void extractTex(FrameDataTexAbr* _frame) = 0;


	protected:


	private:
		void extract(FrameDataAbr* _frame)override
		{
			FrameDataTexAbr* frame = static_cast<FrameDataTexAbr*>(_frame);
			extractTex(frame);
		}
	};


}
