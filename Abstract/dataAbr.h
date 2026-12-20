#pragma once

#include <cstdint>
#include <limits>
#include <vector>
#include <memory>
#include <string>

namespace SLAM_LYJ_Abstract
{
	struct FrameDataAbr
	{
		virtual ~FrameDataAbr() = default;
		unsigned int id = std::numeric_limits<unsigned int>::max();
	};


	struct MatchDataAbr
	{
		virtual ~MatchDataAbr() = default;
		std::uint64_t id = std::numeric_limits<std::uint64_t>::max();




		static void twoUint32toUint64(const unsigned int& u32i, const unsigned int& u32j, std::uint64_t& u64)
		{
			if (u32i <= u32j)
				u64 = (static_cast<std::uint64_t>(u32i) << 32) | static_cast<std::uint64_t>(u32j);
			else
				u64 = (static_cast<std::uint64_t>(u32j) << 32) | static_cast<std::uint64_t>(u32i);
		}
		static void uint64toTwoUint32(const std::uint64_t& u64, unsigned int& u32i, unsigned int& u32j)
		{
			u32i = static_cast<unsigned int>(u64 >> 32);
			u32j = static_cast<unsigned int>(u64 & 0xFFFFFFFF);
		}


	};



}
