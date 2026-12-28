#pragma once
#include "AbstractTex/dataTexAbr.h"
#include <opencv2/core.hpp>
#include <Eigen/Eigen>
#include <array>
#include <cmath>
#include <fstream>
#include <unordered_map>

using namespace SLAM_LYJ_Abstract;
namespace SLAM_LYJ_Tex
{
	namespace DataTexIO
	{
		inline void writeKeyPoints(std::ofstream& os, const std::vector<cv::KeyPoint>& keypoints)
		{
			COMMON_LYJ2::writeBin(os, static_cast<uint64_t>(keypoints.size()));
			for (const cv::KeyPoint& keypoint : keypoints) {
				COMMON_LYJ2::writeBinDatas(os,
					keypoint.pt.x,
					keypoint.pt.y,
					keypoint.size,
					keypoint.angle,
					keypoint.response,
					keypoint.octave,
					keypoint.class_id);
			}
		}

		inline void readKeyPoints(std::ifstream& is, std::vector<cv::KeyPoint>& keypoints)
		{
			uint64_t size = 0;
			COMMON_LYJ2::readBin(is, size);
			keypoints.resize(static_cast<size_t>(size));
			for (cv::KeyPoint& keypoint : keypoints) {
				COMMON_LYJ2::readBinDatas(is,
					keypoint.pt.x,
					keypoint.pt.y,
					keypoint.size,
					keypoint.angle,
					keypoint.response,
					keypoint.octave,
					keypoint.class_id);
			}
		}

		inline void writeDMatches(std::ofstream& os, const std::vector<cv::DMatch>& matches)
		{
			COMMON_LYJ2::writeBin(os, static_cast<uint64_t>(matches.size()));
			for (const cv::DMatch& match : matches) {
				COMMON_LYJ2::writeBinDatas(os, match.queryIdx, match.trainIdx, match.imgIdx, match.distance);
			}
		}

		inline void readDMatches(std::ifstream& is, std::vector<cv::DMatch>& matches)
		{
			uint64_t size = 0;
			COMMON_LYJ2::readBin(is, size);
			matches.resize(static_cast<size_t>(size));
			for (cv::DMatch& match : matches) {
				COMMON_LYJ2::readBinDatas(is, match.queryIdx, match.trainIdx, match.imgIdx, match.distance);
			}
		}

		inline void writePoint3ds(std::ofstream& os, const std::vector<cv::Point3d>& points)
		{
			COMMON_LYJ2::writeBin(os, static_cast<uint64_t>(points.size()));
			for (const cv::Point3d& point : points) {
				COMMON_LYJ2::writeBinDatas(os, point.x, point.y, point.z);
			}
		}

		inline void readPoint3ds(std::ifstream& is, std::vector<cv::Point3d>& points)
		{
			uint64_t size = 0;
			COMMON_LYJ2::readBin(is, size);
			points.resize(static_cast<size_t>(size));
			for (cv::Point3d& point : points) {
				COMMON_LYJ2::readBinDatas(is, point.x, point.y, point.z);
			}
		}

		inline void writeMat(std::ofstream& os, const cv::Mat& mat)
		{
			const int rows = mat.rows;
			const int cols = mat.cols;
			const int type = mat.type();
			const uint64_t bytes = mat.empty() ? 0 : static_cast<uint64_t>(mat.total() * mat.elemSize());
			COMMON_LYJ2::writeBinDatas(os, rows, cols, type, bytes);
			if (bytes == 0) {
				return;
			}
			if (mat.isContinuous()) {
				os.write(reinterpret_cast<const char*>(mat.data), static_cast<std::streamsize>(bytes));
			}
			else {
				cv::Mat continuous = mat.clone();
				os.write(reinterpret_cast<const char*>(continuous.data), static_cast<std::streamsize>(bytes));
			}
		}

		inline void readMat(std::ifstream& is, cv::Mat& mat)
		{
			int rows = 0;
			int cols = 0;
			int type = 0;
			uint64_t bytes = 0;
			COMMON_LYJ2::readBinDatas(is, rows, cols, type, bytes);
			if (rows <= 0 || cols <= 0 || bytes == 0) {
				mat.release();
				return;
			}
			mat.create(rows, cols, type);
			const uint64_t expected_bytes = static_cast<uint64_t>(mat.total() * mat.elemSize());
			if (expected_bytes != bytes) {
				mat.release();
				is.setstate(std::ios::failbit);
				return;
			}
			is.read(reinterpret_cast<char*>(mat.data), static_cast<std::streamsize>(bytes));
		}

		inline void writeVector3fs(std::ofstream& os, const std::vector<Eigen::Vector3f>& points)
		{
			COMMON_LYJ2::writeBin(os, static_cast<uint64_t>(points.size()));
			for (const Eigen::Vector3f& point : points) {
				COMMON_LYJ2::writeBinDatas(os, point(0), point(1), point(2));
			}
		}

		inline void readVector3fs(std::ifstream& is, std::vector<Eigen::Vector3f>& points)
		{
			uint64_t size = 0;
			COMMON_LYJ2::readBin(is, size);
			points.resize(static_cast<size_t>(size));
			for (Eigen::Vector3f& point : points) {
				COMMON_LYJ2::readBinDatas(is, point(0), point(1), point(2));
			}
		}
	}

	struct CameraPose {
		bool valid = false;
		cv::Matx33d R = cv::Matx33d::eye();
		cv::Vec3d t = cv::Vec3d(0.0, 0.0, 0.0);

		void write_binary(std::ofstream& os) const
		{
			COMMON_LYJ2::writeBin(os, valid);
			os.write(reinterpret_cast<const char*>(R.val), sizeof(double) * 9);
			os.write(reinterpret_cast<const char*>(t.val), sizeof(double) * 3);
		}

		void read_binary(std::ifstream& is)
		{
			COMMON_LYJ2::readBin(is, valid);
			is.read(reinterpret_cast<char*>(R.val), sizeof(double) * 9);
			is.read(reinterpret_cast<char*>(t.val), sizeof(double) * 3);
		}
	};

	struct WorldBoundingBox {
		Eigen::Vector3f minP = Eigen::Vector3f::Zero();
		Eigen::Vector3f maxP = Eigen::Vector3f::Zero();
		double volume = 0.0;
		bool valid = false;
	};

	struct FrameDataTex : public FrameDataTexAbr
	{
		COMMON_LYJ::CompressedImage ownedComImg;

		// Feature storage. The legacy names are kept for binary/text format compatibility.
		std::vector<cv::KeyPoint> orbKeypoints;
		cv::Mat orbDescriptors;

		//pure2d
		std::vector<int> keypoint_to_landmark;
		bool registered = false;

		// Returns the pose that should be used by geometry code. Multi-camera
		// frames override this to derive the sub-camera pose from the rig pose.
		virtual COMMON_LYJ::Pose3D getTcw() const { return Tcw; }
		virtual void setTcw(const COMMON_LYJ::Pose3D& pose) { Tcw = pose; }

		//with mesh
		WorldBoundingBox worldBoundingBox;
		std::vector<int> visibleFaceIds;
		std::vector<float> keypointDepths;
		std::vector<int> fIds;
		// Texture-mesh joint optimisation keyframe bookkeeping (in memory).
		bool isKeyframe = false;
		std::vector<int> refKeyframeIds;   // reference keyframe view indices (<= 3) for PnP
		std::vector<Eigen::Vector3f> keypointNormals; // world-space face normal

		void write_binary(std::ofstream& os) const override
		{
			const bool hasImage = comImg != nullptr;
			COMMON_LYJ2::writeBinDatas(os, id, hasImage);
			if (hasImage) {
				COMMON_LYJ2::writeBin(os, *comImg);
			}
			COMMON_LYJ2::writeBinDatas(os, Tcw, registered, keypoint_to_landmark, fIds, keypointDepths,
				worldBoundingBox.minP(0), worldBoundingBox.minP(1), worldBoundingBox.minP(2),
				worldBoundingBox.maxP(0), worldBoundingBox.maxP(1), worldBoundingBox.maxP(2),
				worldBoundingBox.volume, worldBoundingBox.valid);
			cam->write_binary(os);
			DataTexIO::writeKeyPoints(os, orbKeypoints);
			DataTexIO::writeMat(os, orbDescriptors);
		}

		void read_binary(std::ifstream& is) override
		{
			bool hasImage = false;
			COMMON_LYJ2::readBinDatas(is, id, hasImage);
			if (hasImage) {
				COMMON_LYJ2::readBin(is, ownedComImg);
				comImg = &ownedComImg;
			}
			else {
				comImg = nullptr;
			}
			COMMON_LYJ2::readBinDatas(is, Tcw, registered, keypoint_to_landmark, fIds, keypointDepths,
				worldBoundingBox.minP(0), worldBoundingBox.minP(1), worldBoundingBox.minP(2),
				worldBoundingBox.maxP(0), worldBoundingBox.maxP(1), worldBoundingBox.maxP(2),
				worldBoundingBox.volume, worldBoundingBox.valid);
			cam = COMMON_LYJ::CameraModule::read_binary_shared(is);
			if (!cam) is.setstate(std::ios::failbit);
			DataTexIO::readKeyPoints(is, orbKeypoints);
			DataTexIO::readMat(is, orbDescriptors);
			if (keypoint_to_landmark.size() != orbKeypoints.size()) {
				keypoint_to_landmark.assign(orbKeypoints.size(), -1);
			}
			if (keypointDepths.size() != orbKeypoints.size()) {
				keypointDepths.assign(orbKeypoints.size(), 0.0f);
			}
			if (fIds.size() != orbKeypoints.size()) {
				fIds.assign(orbKeypoints.size(), -1);
			}
		}

		bool getKeypointCameraPoint(int keypoint_id, Eigen::Vector3f& point) const
		{
			if (keypoint_id < 0 ||
				keypoint_id >= static_cast<int>(orbKeypoints.size()) ||
				keypoint_id >= static_cast<int>(keypointDepths.size()))
			{
				return false;
			}
			const float depth = keypointDepths[static_cast<size_t>(keypoint_id)];
			if (!std::isfinite(depth) || depth <= 1e-6f) {
				return false;
			}
			const cv::Point2f& kp = orbKeypoints[static_cast<size_t>(keypoint_id)].pt;
			if (!cam) return false;
			cam->image2World(kp.x, kp.y, depth, point);
			return point.allFinite() &&
				(cam->getType() == COMMON_LYJ::FISHEYE ? point.norm() > 1e-6f : point(2) > 1e-6f);
		}

		void syncFromPose()
		{
		}

		void syncToPose()
		{
		}
	};

	// A fixed multi-camera rig. Each entry maps a sub-camera coordinate into
	// the main-camera coordinate system: p_main = T_main_sub * p_sub.
	struct MultiCameraRig
	{
		unsigned int mainCameraId = 0;
		std::unordered_map<unsigned int, COMMON_LYJ::Pose3D> subCameraToMain;

		void setSubCameraPose(unsigned int subCameraId,
			const COMMON_LYJ::Pose3D& mainFromSub)
		{
			subCameraToMain[subCameraId] = mainFromSub;
		}

		bool hasSubCamera(unsigned int subCameraId) const
		{
			return subCameraToMain.find(subCameraId) != subCameraToMain.end();
		}

		COMMON_LYJ::Pose3D getSubCameraTcw(
			unsigned int subCameraId,
			const COMMON_LYJ::Pose3D& mainTcw) const
		{
			const auto iter = subCameraToMain.find(subCameraId);
			if (iter == subCameraToMain.end())
				return mainTcw;
			COMMON_LYJ::Pose3D mainFromSub = iter->second;
			// Tcw maps world points into the camera frame. Convert the main
			// camera coordinates into the sub-camera coordinates first:
			// Tcw_sub = inverse(T_main_sub) * Tcw_main.
			return mainFromSub.inversed() * mainTcw;
		}
	};

	// One image from a multi-camera capture. The inherited Tcw is the pose of
	// the main camera; getTcw() derives the pose of subTexId through the rig.
	struct MultiFrameDataTex : public FrameDataTex
	{
		unsigned int frameId = 0;
		unsigned int subTexId = 0;
		MultiCameraRig* cameraRig = nullptr;
		// When false the sub-camera pose is optimized independently instead of
		// being derived from the main camera through the rig.
		bool fixedRig = true;

		COMMON_LYJ::Pose3D getTcw() const override
		{
			return cameraRig == nullptr || !fixedRig
				? Tcw
				: cameraRig->getSubCameraTcw(subTexId, Tcw);
		}

		void setTcw(const COMMON_LYJ::Pose3D& pose) override
		{
			if (cameraRig == nullptr || !fixedRig || subTexId == cameraRig->mainCameraId)
			{
				Tcw = pose;
				return;
			}
			// Optimizers update the effective sub-camera pose. Convert it back to
			// the shared main-camera pose before storing it.
			const auto iter = cameraRig->subCameraToMain.find(subTexId);
			Tcw = iter == cameraRig->subCameraToMain.end()
				? pose
				: iter->second * pose;
		}
	};

	inline void synchronizeMultiCameraRigPoses(const std::vector<FrameDataTex*>& frames)
	{
		std::unordered_map<unsigned int, FrameDataTex*> main_frames;
		for (FrameDataTex* frame : frames)
		{
			auto* multi = dynamic_cast<MultiFrameDataTex*>(frame);
			if (multi != nullptr && multi->cameraRig != nullptr &&
				multi->subTexId == multi->cameraRig->mainCameraId)
				main_frames[multi->frameId] = multi;
		}
		for (FrameDataTex* frame : frames)
		{
			auto* multi = dynamic_cast<MultiFrameDataTex*>(frame);
			if (multi == nullptr || multi->cameraRig == nullptr ||
				!multi->fixedRig ||
				multi->subTexId == multi->cameraRig->mainCameraId)
				continue;
			auto iter = main_frames.find(multi->frameId);
			if (iter != main_frames.end() && iter->second != nullptr)
				multi->Tcw = iter->second->Tcw;
		}
	}



	struct Landmark {
		int64_t id = -1;
		cv::Point3d position;
		cv::Vec3b color = cv::Vec3b(255, 255, 255);
		std::vector<std::pair<int, int>> observations;

		void syncFromPoint()
		{
		}

		void syncToPoint()
		{
		}
	};
	struct InitialPairCandidate {
		int view_a = -1;
		int view_b = -1;
		int triangulated_points = 0;
		double median_parallax_deg = 0.0;
		int inliers = 0;
		int model_type = 0; // 0: unknown, 1: essential, 2: homography.
		CameraPose relative_pose;
		std::array<double, 4> plane = { 0.0, 0.0, 1.0, 0.0 };
		bool valid = false;
		std::vector<cv::DMatch> usable_matches;
		std::vector<cv::Point3d> usable_points;

		void write_binary(std::ofstream& os) const
		{
			COMMON_LYJ2::writeBinDatas(os,
				view_a,
				view_b,
				triangulated_points,
				median_parallax_deg,
				inliers,
				model_type,
				relative_pose,
				plane,
				valid);
			DataTexIO::writeDMatches(os, usable_matches);
			DataTexIO::writePoint3ds(os, usable_points);
		}

		void read_binary(std::ifstream& is)
		{
			COMMON_LYJ2::readBinDatas(is,
				view_a,
				view_b,
				triangulated_points,
				median_parallax_deg,
				inliers,
				model_type,
				relative_pose,
				plane,
				valid);
			DataTexIO::readDMatches(is, usable_matches);
			DataTexIO::readPoint3ds(is, usable_points);
		}
	};
	struct MatchDataTex : public MatchDataTexAbr
	{
		COMMON_LYJ::Pose3D T21;

		std::vector<cv::DMatch> orbMatches;
		std::vector<char> orbMatchInliers;
		int orbMatchInlierCount = 0;
		InitialPairCandidate orbInitialCandidate;

		void write_binary(std::ofstream& os) const override
		{
			COMMON_LYJ2::writeBinDatas(os, id, T21, orbMatchInliers, orbMatchInlierCount, orbInitialCandidate);
			DataTexIO::writeDMatches(os, orbMatches);
		}

		void read_binary(std::ifstream& is) override
		{
			COMMON_LYJ2::readBinDatas(is, id, T21, orbMatchInliers, orbMatchInlierCount, orbInitialCandidate);
			DataTexIO::readDMatches(is, orbMatches);
		}
	};
}
