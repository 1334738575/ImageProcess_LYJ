set(dbow3 thirdParty/DBoW3/src)
add_library(slam_dbow3 OBJECT
    ${dbow3}/BowVector.cpp
    ${dbow3}/Database.cpp
    ${dbow3}/DescManip.cpp
    ${dbow3}/FeatureVector.cpp
    ${dbow3}/QueryResults.cpp
    ${dbow3}/ScoringObject.cpp
    ${dbow3}/Vocabulary.cpp
    ${dbow3}/quicklz.c)
target_include_directories(slam_dbow3 PUBLIC ${dbow3})
target_link_libraries(slam_dbow3 PUBLIC opencv_core opencv_features2d)
target_compile_definitions(slam_dbow3 PRIVATE NOMINMAX)

slam_shared_library(ImageProcess_LYJ
    ImageCommon/PanoramaPinhole.cpp
    ImageCommon/FisheyeViews.cpp
    ImageCommon/FrameInput.cpp
    ImageCommon/TexCorrespondGraph.cpp
    extractor/extractorTex.cpp
    extractor/orb3Extractor.cpp
    matcher/AlikedFeatureMatcher.cpp
    matcher/matcherTex.cpp
    matcher/GpuEssentialRansac.cpp
    pairGenerator/pairGeneratorTex.cpp)
slam_headers(ImageProcess_LYJ
    Abstract AbstractTex AbstractTexSimple
    ImageCommon/dataTex.h ImageCommon/FisheyeView.h ImageCommon/FisheyeViews.h
    ImageCommon/FrameInput.h ImageCommon/PanoramaPinhole.h ImageCommon/TexCorrespondGraph.h
    extractor/extractorTex.h extractor/orb3Extractor.h
    matcher/AlikedFeatureMatcher.h matcher/matcherTex.h pairGenerator/pairGeneratorTex.h)
target_link_libraries(ImageProcess_LYJ
    PUBLIC COMMON_LYJ opencv_features2d opencv_imgproc opencv_imgcodecs
    PRIVATE slam_dbow3 opencv_calib3d)

if(SLAM_LYJ_USE_EXTERNAL_POSELIB)
    target_compile_definitions(ImageProcess_LYJ PUBLIC SLAM_LYJ_USE_EXTERNAL_POSELIB=1)
    target_include_directories(ImageProcess_LYJ PRIVATE "${SLAM_LYJ_POSELIB_INCLUDE_DIR}")
    target_link_libraries(ImageProcess_LYJ PRIVATE "${SLAM_LYJ_POSELIB_LIBRARY}")
else()
    add_subdirectory(thirdParty/PoselibLyj)
    target_link_libraries(ImageProcess_LYJ PRIVATE PoselibLyj::PoselibLyj)
endif()

if(SLAM_LYJ_WITH_SIFTGPU)
    find_package(OpenGL REQUIRED)
    find_library(SLAM_LYJ_SIFTGPU_LIBRARY siftgpu REQUIRED)
    find_library(SLAM_LYJ_GLEW_LIBRARY NAMES libglew32 GLEW REQUIRED)
    target_compile_definitions(ImageProcess_LYJ PUBLIC SLAM_LYJ_WITH_SIFTGPU=1 GLEW_STATIC=1)
    target_link_libraries(ImageProcess_LYJ PUBLIC SiftGPU::Headers)
    target_link_libraries(ImageProcess_LYJ PRIVATE "${SLAM_LYJ_SIFTGPU_LIBRARY}" "${SLAM_LYJ_GLEW_LIBRARY}" OpenGL::GL)
    if(WIN32)
        target_link_libraries(ImageProcess_LYJ PRIVATE glu32 gdi32 user32 winmm)
    endif()
endif()
if(SLAM_LYJ_ENABLE_CUDA)
    foreach(descriptor ORB SIFT)
        if(SLAM_LYJ_WITH_CUDA_${descriptor}_MATCHER)
            target_compile_definitions(ImageProcess_LYJ PRIVATE SLAM_LYJ_WITH_CUDA_${descriptor}_MATCHER=1)
            target_link_libraries(ImageProcess_LYJ PRIVATE CUDA_LYJ CUDA::cudart)
        endif()
    endforeach()
endif()
if(SLAM_LYJ_WITH_VULKAN_ORB_MATCHER)
    target_link_libraries(ImageProcess_LYJ PRIVATE slam_vulkan)
    target_compile_definitions(ImageProcess_LYJ PRIVATE SLAM_LYJ_WITH_VULKAN_ORB_MATCHER=1)
endif()
if(SLAM_LYJ_WITH_VULKAN_ALIKED)
    target_link_libraries(ImageProcess_LYJ PRIVATE AlikedVulkan::AlikedVulkan)
    target_include_directories(ImageProcess_LYJ PRIVATE thirdParty)
    target_link_libraries(ImageProcess_LYJ PRIVATE Vulkan::Vulkan ${CMAKE_DL_LIBS})
    target_compile_definitions(ImageProcess_LYJ PUBLIC SLAM_LYJ_WITH_VULKAN_ALIKED=1)
endif()
