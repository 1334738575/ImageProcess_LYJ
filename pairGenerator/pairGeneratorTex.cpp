#include "pairGeneratorTex.h"

#include <DBoW3.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <unordered_set>
#include <thread>
#include <vector>
#if defined(_MSC_VER)
#include <intrin.h>
#endif

using namespace SLAM_LYJ_Abstract;
namespace SLAM_LYJ_Tex
{
	struct PairGeneratorTex::DbowState
	{
		std::unique_ptr<DBoW3::Vocabulary> vocabulary;
		std::vector<DBoW3::BowVector> frameVectors;
		std::vector<unsigned char> validFrameVectors;
		bool ready = false;
	};

	static std::vector<int> collectVisibleFaceIds(const FrameDataTex* frame)
	{
		std::vector<int> face_ids;
		if (frame == nullptr)
			return face_ids;

		const std::vector<int>* source = &frame->visibleFaceIds;
		if (source->empty())
			source = &frame->fIds;

		face_ids.reserve(source->size());
		for (int face_id : *source)
		{
			if (face_id >= 0)
				face_ids.push_back(face_id);
		}
		std::sort(face_ids.begin(), face_ids.end());
		face_ids.erase(std::unique(face_ids.begin(), face_ids.end()), face_ids.end());
		return face_ids;
	}

	static double visibleFaceOverlapRatio(const std::vector<int>& lhs, const std::vector<int>& rhs)
	{
		if (lhs.empty() || rhs.empty())
			return 0.0;

		size_t lhs_index = 0;
		size_t rhs_index = 0;
		size_t overlap = 0;
		while (lhs_index < lhs.size() && rhs_index < rhs.size())
		{
			if (lhs[lhs_index] == rhs[rhs_index])
			{
				++overlap;
				++lhs_index;
				++rhs_index;
			}
			else if (lhs[lhs_index] < rhs[rhs_index])
			{
				++lhs_index;
			}
			else
			{
				++rhs_index;
			}
		}

		const double base = static_cast<double>(std::min(lhs.size(), rhs.size()));
		if (base <= 0.0)
			return 0.0;
		return static_cast<double>(overlap) / base;
	}

	static size_t countNewVisibleFaces(
		const std::vector<int>& visibleFaces,
		const std::unordered_set<int>& coveredFaces)
	{
		size_t new_face_count = 0;
		for (int face_id : visibleFaces)
		{
			if (coveredFaces.find(face_id) == coveredFaces.end())
				++new_face_count;
		}
		return new_face_count;
	}

	PairGeneratorTex::PairGeneratorTex(COMMON_LYJ::ThreadPool* _parallel)
		: PairGeneratorTex(Option{}, _parallel)
	{
	}

	PairGeneratorTex::PairGeneratorTex(Option _opt, COMMON_LYJ::ThreadPool* _parallel)
		:PairGeneratorTexAbr(_parallel), opt_(_opt)
	{
	}
	PairGeneratorTex::~PairGeneratorTex()
	{
	}

	void PairGeneratorTex::generatePairsTex(const std::vector<FrameDataTexAbr*>& _frameDatas, std::vector<std::vector<bool>>& _pairDatas)
	{
		// Multi-camera captures are grouped by frameId. Match every sub-camera
		// in the previous/next capture, but never two images from one capture.
		bool has_multi_camera_frames = false;
		std::map<unsigned int, std::vector<size_t>> frame_groups;
		for (size_t view_id = 0; view_id < _frameDatas.size(); ++view_id)
		{
			const auto* frame = dynamic_cast<const MultiFrameDataTex*>(_frameDatas[view_id]);
			if (frame == nullptr)
				continue;
			has_multi_camera_frames = true;
			frame_groups[frame->frameId].push_back(view_id);
		}
		if (has_multi_camera_frames)
		{
			_pairDatas.assign(_frameDatas.size(), std::vector<bool>(_frameDatas.size(), false));
			// Multi-camera/fisheye captures use the configured sequence window.
			// Do not force a previous/next capture pair: a larger nnSeq is
			// intentionally allowed to bridge dropped frames and motion gaps.
			const size_t sequence_window = opt_.nnSeq > 0
				? static_cast<size_t>(opt_.nnSeq) : 0U;
			std::vector<std::vector<size_t>> groups;
			groups.reserve(frame_groups.size());
			for (const auto& group : frame_groups)
				groups.push_back(group.second);
			for (size_t group_id = 0; group_id < groups.size(); ++group_id)
			{
				const size_t end_group = std::min(groups.size(), group_id + sequence_window);
				for (size_t other_group = group_id + 1; other_group < end_group; ++other_group)
					for (size_t first : groups[group_id])
						for (size_t second : groups[other_group])
						{
							const auto* first_frame = dynamic_cast<const MultiFrameDataTex*>(_frameDatas[first]);
							const auto* second_frame = dynamic_cast<const MultiFrameDataTex*>(_frameDatas[second]);
							if (!opt_.matchCrossCameraTemporal && first_frame != nullptr &&
								second_frame != nullptr && first_frame->subTexId != second_frame->subTexId)
								continue;
							if (first != second)
								_pairDatas[std::min(first, second)][std::max(first, second)] = true;
						}
			}
			std::cout << "[pair-gen] multi-camera temporal pairs=";
			size_t pair_count = 0;
			for (size_t i = 0; i < _pairDatas.size(); ++i)
				for (size_t j = i + 1; j < _pairDatas.size(); ++j)
					pair_count += _pairDatas[i][j] ? 1U : 0U;
			std::cout << pair_count << " (sequence window=" << opt_.nnSeq << ")\n";
			return;
		}
		if (!opt_.useVisibleFacePairing)
		{
			prepareBoundingBoxes(_frameDatas);
			prepareDbow(_frameDatas);
			PairGeneratorTexAbr::generatePairsTex(_frameDatas, _pairDatas);
			reportDbowStats();
			return;
		}

		const size_t frame_count = _frameDatas.size();
		_pairDatas.assign(frame_count, std::vector<bool>(frame_count, false));
		if (frame_count == 0)
			return;

		std::vector<std::vector<int>> visible_faces(frame_count);
		bool has_visible_face_data = false;
		for (size_t frame_id = 0; frame_id < frame_count; ++frame_id)
		{
			const FrameDataTex* frame = static_cast<const FrameDataTex*>(_frameDatas[frame_id]);
			visible_faces[frame_id] = collectVisibleFaceIds(frame);
			if (!visible_faces[frame_id].empty())
				has_visible_face_data = true;
		}

		if (!has_visible_face_data)
		{
			prepareBoundingBoxes(_frameDatas);
			prepareDbow(_frameDatas);
			PairGeneratorTexAbr::generatePairsTex(_frameDatas, _pairDatas);

			// If the supplied mesh is not in the same coordinate frame as the
			// prior trajectory (a common case for external room scans), face
			// visibility is empty. Fall back to prior camera proximity so a
			// trajectory that revisits a place still gets long-baseline pairs.
			size_t proximity_pairs = 0;
			if (frame_count > 2)
			{
				std::vector<Eigen::Vector3d> centers(frame_count);
				std::vector<Eigen::Vector3d> forwards(frame_count);
				std::vector<double> steps;
				for (size_t i = 0; i < frame_count; ++i)
				{
					const FrameDataTex* frame = static_cast<const FrameDataTex*>(_frameDatas[i]);
					centers[i] = COMMON_LYJ::Pose3D::center3D(frame->getTcw());
					forwards[i] = frame->getTcw().getR().transpose() * Eigen::Vector3d::UnitZ();
					if (i > 0)
						steps.push_back((centers[i] - centers[i - 1]).norm());
				}
				double median_step = 0.0;
				if (!steps.empty())
				{
					std::nth_element(steps.begin(), steps.begin() + steps.size() / 2, steps.end());
					median_step = steps[steps.size() / 2];
				}
				const double proximity = std::max(median_step * 6.0, 1e-3);
				for (size_t id1 = 0; id1 < frame_count; ++id1)
				{
					for (size_t id2 = id1 + static_cast<size_t>(std::max(1, opt_.nnSeq));
						 id2 < frame_count; ++id2)
					{
						if (_pairDatas[id1][id2])
							continue;
						const double distance = (centers[id1] - centers[id2]).norm();
						if (distance > proximity)
							continue;
						if (forwards[id1].dot(forwards[id2]) < 0.5)
							continue;
						_pairDatas[id1][id2] = true;
						++proximity_pairs;
					}
				}
			}
			std::cout << "[pair-gen] visible-face data unavailable; prior-proximity-pairs="
				<< proximity_pairs << "\n";
			reportDbowStats();
			return;
		}

		size_t total_pair_count = 0;
		auto markPair = [&](size_t id1, size_t id2) -> bool
		{
			if (id1 == id2 || id1 >= frame_count || id2 >= frame_count)
				return false;
			if (id1 > id2)
				std::swap(id1, id2);
			if (_pairDatas[id1][id2])
				return false;
			_pairDatas[id1][id2] = true;
			++total_pair_count;
			return true;
		};

		size_t sequence_pair_count = 0;
		if (opt_.nnSeq > 0)
		{
			for (size_t id1 = 0; id1 < frame_count; ++id1)
			{
				const size_t end_id = std::min(
					frame_count,
					id1 + static_cast<size_t>(opt_.nnSeq));
				for (size_t id2 = id1 + 1; id2 < end_id; ++id2)
				{
					if (markPair(id1, id2))
						++sequence_pair_count;
				}
			}
		}

		size_t visible_pair_count = 0;
		size_t frames_with_faces = 0;
		{
			// Evaluate every pair, not only a greedy keyframe subset: two frames
			// far apart in time but looking at the same mesh faces must still form
			// a match pair. There is deliberately no per-frame pair cap here.
			//
			// The visible-face lists hold ~4e5 faces per frame here, so the
			// two-pointer merge over all ~5e5 pairs is ~2e11 steps (hours).
			// Pack the lists into bitsets and popcount the ANDs instead
			// (parallel over id1).
			auto popcount64 = [](uint64_t x) -> size_t {
#if defined(_MSC_VER)
				return static_cast<size_t>(__popcnt64(x));
#else
				return static_cast<size_t>(__builtin_popcountll(x));
#endif
			};
			int max_face = -1;
			for (size_t f = 0; f < frame_count; ++f)
				for (int id : visible_faces[f])
					if (id > max_face) max_face = id;
			const size_t word_count = max_face >= 0 ? (static_cast<size_t>(max_face) + 64) / 64 : 0;
			std::vector<size_t> face_counts(frame_count, 0);
			std::vector<std::vector<uint64_t>> masks(frame_count);
			for (size_t f = 0; f < frame_count; ++f)
			{
				face_counts[f] = visible_faces[f].size();
				if (face_counts[f] > 0)
					++frames_with_faces;
				if (visible_faces[f].empty() || word_count == 0)
					continue;
				masks[f].assign(word_count, 0);
				for (int id : visible_faces[f])
					if (id >= 0)
						masks[f][static_cast<size_t>(id) >> 6] |= (uint64_t(1) << (id & 63));
				std::vector<int>().swap(visible_faces[f]);
			}
			const int max_per_frame = opt_.maxPairsPerFrame;
			struct VisiblePairCandidate { double ratio; uint32_t a; uint32_t b; };
			std::mutex candidate_mutex;
			std::vector<VisiblePairCandidate> candidates;
			std::atomic<size_t> pair_counter{ 0 };
			const unsigned int thread_count = std::max(1u, std::thread::hardware_concurrency());
			COMMON_LYJ::ThreadPool pool(static_cast<int>(thread_count));
			pool.processWithId([&](uint64_t begin, uint64_t end, uint32_t) {
				size_t local = 0;
				std::vector<VisiblePairCandidate> local_candidates;
				for (uint64_t ii = begin; ii < end; ++ii)
				{
					const size_t id1 = static_cast<size_t>(ii);
					if (face_counts[id1] == 0)
						continue;
					const uint64_t* m1 = masks[id1].data();
					for (size_t id2 = id1 + 1; id2 < frame_count; ++id2)
					{
						if (face_counts[id2] == 0)
							continue;
						const uint64_t* m2 = masks[id2].data();
						size_t overlap = 0;
						for (size_t w = 0; w < word_count; ++w)
							overlap += popcount64(m1[w] & m2[w]);
						const double overlap_ratio = static_cast<double>(overlap) /
							static_cast<double>(std::min(face_counts[id1], face_counts[id2]));
						if (overlap_ratio > static_cast<double>(opt_.pairOverlapRatio))
						{
							if (max_per_frame > 0)
							{
								local_candidates.push_back({ overlap_ratio,
									static_cast<uint32_t>(id1), static_cast<uint32_t>(id2) });
							}
							else if (!_pairDatas[id1][id2])
							{
								_pairDatas[id1][id2] = true;
								++local;
							}
						}
					}
				}
				if (!local_candidates.empty())
				{
					std::lock_guard<std::mutex> lock(candidate_mutex);
					candidates.insert(candidates.end(), local_candidates.begin(), local_candidates.end());
				}
				pair_counter += local;
			}, 0, frame_count);
			visible_pair_count = pair_counter.load();
			if (max_per_frame > 0 && !candidates.empty())
			{
				// Per-image cap: add visible-face candidates greedily by overlap
				// ratio (high overlap first) while both frames stay <= max pairs.
				// Sequence pairs were already marked into _pairDatas above.
				std::sort(candidates.begin(), candidates.end(),
					[](const VisiblePairCandidate& x, const VisiblePairCandidate& y) { return x.ratio > y.ratio; });
				std::vector<int> degree(frame_count, 0);
				for (size_t a = 0; a < frame_count; ++a)
					for (size_t b = a + 1; b < frame_count; ++b)
						if (_pairDatas[a][b])
						{
							++degree[a];
							++degree[b];
						}
				for (const VisiblePairCandidate& c : candidates)
				{
					if (degree[c.a] >= max_per_frame || degree[c.b] >= max_per_frame)
						continue;
					if (_pairDatas[c.a][c.b])
						continue;
					_pairDatas[c.a][c.b] = true;
					++degree[c.a];
					++degree[c.b];
					++visible_pair_count;
				}
			}
			total_pair_count += visible_pair_count;
			if (max_per_frame > 0)
			{
				size_t max_degree = 0, min_degree = frame_count;
				std::vector<int> degree(frame_count, 0);
				for (size_t a = 0; a < frame_count; ++a)
					for (size_t b = a + 1; b < frame_count; ++b)
						if (_pairDatas[a][b]) { ++degree[a]; ++degree[b]; }
				for (size_t a = 0; a < frame_count; ++a)
				{
					max_degree = std::max(max_degree, static_cast<size_t>(degree[a]));
					min_degree = std::min(min_degree, static_cast<size_t>(degree[a]));
				}
				std::cout << "[pair-gen] per-frame pair cap=" << max_per_frame
				          << ", pairs per frame min=" << min_degree << " max=" << max_degree << "\n";
			}
		}

		std::cout << "[pair-gen] visible-face frames=" << frame_count
			<< ", frames-with-faces=" << frames_with_faces
			<< ", seq-pairs=" << sequence_pair_count
			<< ", visible-pairs=" << visible_pair_count
			<< ", total-pairs=" << total_pair_count
			<< ", overlap-th=" << opt_.pairOverlapRatio << "\n";
	}

	float PairGeneratorTex::boundingBoxOverlapRatio(const WorldBoundingBox& _box1, const WorldBoundingBox& _box2)
	{
		if (!_box1.valid || !_box2.valid)
			return 0.0f;

		const Eigen::Vector3f inter_min = _box1.minP.cwiseMax(_box2.minP);
		const Eigen::Vector3f inter_max = _box1.maxP.cwiseMin(_box2.maxP);
		const Eigen::Vector3f inter_extent = inter_max - inter_min;
		if (inter_extent(0) <= 0.0f || inter_extent(1) <= 0.0f || inter_extent(2) <= 0.0f)
			return 0.0f;

		const double inter_volume = static_cast<double>(inter_extent(0)) * inter_extent(1) * inter_extent(2);
		const double base_volume = std::min(_box1.volume, _box2.volume);
		if (base_volume <= 0.0 || !std::isfinite(inter_volume))
			return 0.0f;
		return static_cast<float>(std::min(1.0, inter_volume / base_volume));
	}

	void PairGeneratorTex::prepareBoundingBoxes(const std::vector<FrameDataTexAbr*>& _frameDatas)
	{
		boundingBoxes_.assign(_frameDatas.size(), WorldBoundingBox());
		for (size_t i = 0; i < _frameDatas.size(); ++i)
		{
			FrameDataTex* frame = static_cast<FrameDataTex*>(_frameDatas[i]);
			if (frame == nullptr)
				continue;
			boundingBoxes_[i] = frame->worldBoundingBox;
		}
	}

	void PairGeneratorTex::prepareDbow(const std::vector<FrameDataTexAbr*>& _frameDatas)
	{
		dbowState_ = std::make_unique<DbowState>();
		dbowFrameStats_.assign(_frameDatas.size(), DbowFrameStats());
		if (!opt_.enableDbowFilter)
		{
			std::cout << "[DBoW3] overlap candidate filtering disabled\n";
			return;
		}

		try
		{
			int descriptorType = -1;
			int descriptorColumns = 0;
			const char* descriptorName = "unknown";
			for (FrameDataTexAbr* frameAbr : _frameDatas)
			{
				const FrameDataTex* frame = static_cast<const FrameDataTex*>(frameAbr);
				if (frame == nullptr || frame->orbDescriptors.empty())
					continue;
				if (frame->orbDescriptors.type() == CV_32FC1 && frame->orbDescriptors.cols == 128)
				{
					descriptorType = CV_32FC1;
					descriptorColumns = 128;
					descriptorName = "SIFT";
					break;
				}
				if (frame->orbDescriptors.type() == CV_8UC1 && frame->orbDescriptors.cols == 32)
				{
					descriptorType = CV_8UC1;
					descriptorColumns = 32;
					descriptorName = "ORB";
					break;
				}
			}
			if (descriptorType < 0)
			{
				std::cerr << "[DBoW3] no valid SIFT or ORB descriptors; "
					<< "mesh-overlap candidates will not be appearance-filtered\n";
				return;
			}
			if (!opt_.dbowVocabularyPath.empty())
			{
				dbowState_->vocabulary = std::make_unique<DBoW3::Vocabulary>(opt_.dbowVocabularyPath);
				if (dbowState_->vocabulary->empty())
				{
					std::cerr << "[DBoW3] vocabulary is empty: " << opt_.dbowVocabularyPath
						<< "; falling back to dataset training\n";
					dbowState_->vocabulary.reset();
				}
				else if (dbowState_->vocabulary->getDescritorType() != descriptorType ||
					dbowState_->vocabulary->getDescritorSize() != descriptorColumns)
				{
					std::cerr << "[DBoW3] vocabulary descriptor type/size does not match "
						<< descriptorName << "; "
						<< "falling back to dataset training\n";
					dbowState_->vocabulary.reset();
				}
				else
				{
					std::cout << "[DBoW3] loaded vocabulary: " << opt_.dbowVocabularyPath
						<< " (words=" << dbowState_->vocabulary->size() << ")\n";
				}
			}

			if (!dbowState_->vocabulary)
			{
				std::vector<const cv::Mat*> validDescriptors;
				validDescriptors.reserve(_frameDatas.size());
				for (FrameDataTexAbr* frameAbr : _frameDatas)
				{
					const FrameDataTex* frame = static_cast<const FrameDataTex*>(frameAbr);
					if (frame != nullptr && !frame->orbDescriptors.empty() &&
						frame->orbDescriptors.type() == descriptorType &&
						frame->orbDescriptors.cols == descriptorColumns)
					{
						validDescriptors.push_back(&frame->orbDescriptors);
					}
				}

				std::vector<cv::Mat> trainingDescriptors;
				trainingDescriptors.reserve(validDescriptors.size());
				size_t descriptorCount = 0;
				const int totalLimit = std::max(1, opt_.dbowMaxTrainingDescriptors);
				const int balancedLimit = validDescriptors.empty()
					? 1
					: std::max(1, totalLimit / static_cast<int>(validDescriptors.size()));
				const int maxPerFrame = std::max(1,
					std::min(opt_.dbowTrainingDescriptorsPerFrame, balancedLimit));
				for (const cv::Mat* descriptors : validDescriptors)
				{
					const int sampleCount = std::min(descriptors->rows, maxPerFrame);
					cv::Mat samples(sampleCount, descriptors->cols, descriptorType);
					for (int sampleId = 0; sampleId < sampleCount; ++sampleId)
					{
						const int sourceId = sampleCount == 1
							? 0
							: sampleId * (descriptors->rows - 1) / (sampleCount - 1);
						descriptors->row(sourceId).copyTo(samples.row(sampleId));
					}
					trainingDescriptors.push_back(std::move(samples));
					descriptorCount += static_cast<size_t>(sampleCount);
				}

				const int branchingFactor = std::max(2, opt_.dbowBranchingFactor);
				const int depthLevels = std::max(1, opt_.dbowDepthLevels);
				if (trainingDescriptors.size() < 2 || descriptorCount < static_cast<size_t>(branchingFactor))
				{
					std::cerr << "[DBoW3] insufficient valid " << descriptorName
						<< " descriptors for vocabulary training; "
						<< "mesh-overlap candidates will not be appearance-filtered\n";
					return;
				}

				dbowState_->vocabulary = std::make_unique<DBoW3::Vocabulary>(
					branchingFactor, depthLevels, DBoW3::TF_IDF, DBoW3::L1_NORM);
				dbowState_->vocabulary->create(trainingDescriptors);
				if (dbowState_->vocabulary->empty())
				{
					std::cerr << "[DBoW3] dataset vocabulary training produced an empty vocabulary; "
						<< "mesh-overlap candidates will not be appearance-filtered\n";
					return;
				}
				std::cout << "[DBoW3] trained dataset vocabulary from " << trainingDescriptors.size()
					<< " frames and " << descriptorCount << " descriptors"
					<< " (words=" << dbowState_->vocabulary->size() << ")\n";
			}

			dbowState_->frameVectors.resize(_frameDatas.size());
			dbowState_->validFrameVectors.assign(_frameDatas.size(), 0);
			size_t validVectorCount = 0;
			for (size_t i = 0; i < _frameDatas.size(); ++i)
			{
				const FrameDataTex* frame = static_cast<const FrameDataTex*>(_frameDatas[i]);
				if (frame == nullptr || frame->orbDescriptors.empty() ||
					frame->orbDescriptors.type() != descriptorType ||
					frame->orbDescriptors.cols != descriptorColumns)
				{
					continue;
				}
				dbowState_->vocabulary->transform(frame->orbDescriptors, dbowState_->frameVectors[i]);
				if (!dbowState_->frameVectors[i].empty())
				{
					dbowState_->validFrameVectors[i] = 1;
					++validVectorCount;
				}
			}
			dbowState_->ready = validVectorCount >= 2;
			std::cout << "[DBoW3] prepared " << validVectorCount << "/" << _frameDatas.size()
				<< " frame vectors, min score=" << opt_.dbowMinScore << "\n";
		}
		catch (const std::exception& error)
		{
			std::cerr << "[DBoW3] preparation failed: " << error.what()
				<< "; mesh-overlap candidates will not be appearance-filtered\n";
			dbowState_ = std::make_unique<DbowState>();
		}
	}

	void PairGeneratorTex::reportDbowStats() const
	{
		if (!opt_.enableDbowFilter)
			return;

		int candidates = 0;
		int accepted = 0;
		int rejected = 0;
		int unavailable = 0;
		double minScore = std::numeric_limits<double>::infinity();
		double maxScore = -std::numeric_limits<double>::infinity();
		for (const DbowFrameStats& stats : dbowFrameStats_)
		{
			candidates += stats.candidates;
			accepted += stats.accepted;
			rejected += stats.rejected;
			unavailable += stats.unavailable;
			if (stats.accepted + stats.rejected > 0)
			{
				minScore = std::min(minScore, stats.minScore);
				maxScore = std::max(maxScore, stats.maxScore);
			}
		}

		std::cout << "[DBoW3] mesh-overlap candidates=" << candidates
			<< ", accepted=" << accepted
			<< ", rejected=" << rejected
			<< ", unfiltered(no BoW)=" << unavailable;
		if (std::isfinite(minScore) && std::isfinite(maxScore))
			std::cout << ", score range=[" << minScore << ", " << maxScore << "]";
		std::cout << "\n";
	}

	bool PairGeneratorTex::tobePairTex(FrameDataTexAbr* _frame1, FrameDataTexAbr* _frame2)
	{
		return true;
	}

	void PairGeneratorTex::getNearFramesTex(unsigned int _id, const std::vector<FrameDataTexAbr*>& _frameDatas, std::vector<unsigned int>& _nearFrames)
	{
		_nearFrames.clear();
		const unsigned int fSz = static_cast<unsigned int>(_frameDatas.size());
		if (_id >= fSz) {
			return;
		}
		std::set<unsigned int> near_frame_set;

		//seq
		for (unsigned int i = _id + 1; i < fSz; ++i)
		{
			if (i < _id + opt_.nnSeq)
				near_frame_set.insert(i);
		}

		//ol
		if (_id < boundingBoxes_.size() && boundingBoxes_[_id].valid)
		{
			std::vector<std::pair<float, unsigned int>> overlap_candidates;
			for (unsigned int i = _id + 1; i < fSz; ++i)
			{
				if (i >= boundingBoxes_.size() || !boundingBoxes_[i].valid)
					continue;
				const float overlap_ratio = boundingBoxOverlapRatio(boundingBoxes_[_id], boundingBoxes_[i]);
				if (overlap_ratio > 0.0f && overlap_ratio >= opt_.olTh)
					overlap_candidates.push_back({ overlap_ratio, i });
			}
			std::sort(overlap_candidates.begin(), overlap_candidates.end(),
				[](const std::pair<float, unsigned int>& _lhs, const std::pair<float, unsigned int>& _rhs)
				{
					if (_lhs.first != _rhs.first)
						return _lhs.first > _rhs.first;
					return _lhs.second < _rhs.second;
				});

			DbowFrameStats& stats = dbowFrameStats_[_id];
			int overlapAccepted = 0;
			for (const std::pair<float, unsigned int>& candidate : overlap_candidates)
			{
				if (opt_.nnOL >= 0 && overlapAccepted >= opt_.nnOL)
					break;

				const unsigned int candidateId = candidate.second;
				if (near_frame_set.find(candidateId) != near_frame_set.end())
					continue;

				++stats.candidates;
				bool accept = true;
				if (opt_.enableDbowFilter && dbowState_ && dbowState_->ready &&
					_id < dbowState_->validFrameVectors.size() &&
					candidateId < dbowState_->validFrameVectors.size() &&
					dbowState_->validFrameVectors[_id] != 0 &&
					dbowState_->validFrameVectors[candidateId] != 0)
				{
					const double score = dbowState_->vocabulary->score(
						dbowState_->frameVectors[_id], dbowState_->frameVectors[candidateId]);
					stats.minScore = std::min(stats.minScore, score);
					stats.maxScore = std::max(stats.maxScore, score);
					accept = std::isfinite(score) && score >= static_cast<double>(opt_.dbowMinScore);
					if (accept)
						++stats.accepted;
					else
						++stats.rejected;
				}
				else
				{
					++stats.unavailable;
				}

				if (accept)
				{
					near_frame_set.insert(candidateId);
					++overlapAccepted;
				}
			}
		}

		_nearFrames.assign(near_frame_set.begin(), near_frame_set.end());
	}

}
