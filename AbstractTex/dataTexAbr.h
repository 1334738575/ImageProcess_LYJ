#pragma once

#include "Abstract/dataAbr.h"
#include "common/CompressedImage.h"
#include "common/ThreadPool.h"
#include "IO/BaseIO2.h"
#include "base/CameraModule.h"
#include "base/Pose.h"

namespace SLAM_LYJ_Abstract
{
	struct FrameDataTexAbr : public FrameDataAbr
	{
		COMMON_LYJ::CompressedImage* comImg = nullptr;
		std::shared_ptr<COMMON_LYJ::CameraModule> cam =
			std::make_shared<COMMON_LYJ::PinholeCamera>();
		COMMON_LYJ::Pose3D Tcw;
		virtual void write_binary(std::ofstream& os) const
		{
			COMMON_LYJ2::writeBinDatas<const unsigned int, const COMMON_LYJ::CompressedImage&, const COMMON_LYJ::Pose3D&>(os, id, *comImg, Tcw);
			cam->write_binary(os);
		}
		virtual void read_binary(std::ifstream& is)
		{
			COMMON_LYJ2::readBinDatas<unsigned int, COMMON_LYJ::CompressedImage&, COMMON_LYJ::Pose3D&>(is, id, *comImg, Tcw);
			cam = COMMON_LYJ::CameraModule::read_binary_shared(is);
			if (!cam) is.setstate(std::ios::failbit);
		}
	};


	struct MatchDataTexAbr : public MatchDataAbr
	{
		virtual void write_binary(std::ofstream& os) const
		{
			os.write(reinterpret_cast<const char*>(&id), sizeof(unsigned long long) * 1);
		}
		virtual void read_binary(std::ifstream& is)
		{
			is.read(reinterpret_cast<char*>(&id), sizeof(unsigned long long) * 1);
		}

	};



}
