cmake_minimum_required(VERSION 3.10)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(PoselibLyj LANGUAGES CXX)
    set(CMAKE_CXX_STANDARD 14)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_CXX_EXTENSIONS OFF)
    if(NOT EIGEN3_INCLUDE_DIR AND NOT EIGEN3_INCLUDE_DIRS)
        find_package(Eigen3 REQUIRED)
    endif()
endif()

if(MSVC AND MSVC_VERSION LESS 1910)
    message(FATAL_ERROR "PoselibLyj requires Visual Studio 2017 (MSVC 19.10) or newer")
endif()

add_library(poseliblyj STATIC
    src/five_point.cpp
    src/homography.cpp
    src/relative_pose.cpp
)
add_library(PoselibLyj::PoselibLyj ALIAS poseliblyj)

target_include_directories(poseliblyj PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)
target_compile_features(poseliblyj PUBLIC cxx_std_14)
if(MSVC)
    # The generated five-point solver contains large functions. /bigobj keeps
    # debug builds within the COFF section limit on the VS2017 toolchain.
    target_compile_options(poseliblyj PRIVATE /bigobj)
endif()
if(TARGET Eigen3::Eigen)
    target_link_libraries(poseliblyj PUBLIC Eigen3::Eigen)
elseif(TARGET eigen)
    target_link_libraries(poseliblyj PUBLIC eigen)
elseif(EIGEN3_INCLUDE_DIRS)
    target_include_directories(poseliblyj SYSTEM PUBLIC ${EIGEN3_INCLUDE_DIRS})
elseif(EIGEN3_INCLUDE_DIR)
    target_include_directories(poseliblyj SYSTEM PUBLIC ${EIGEN3_INCLUDE_DIR})
else()
    message(FATAL_ERROR "Eigen 3 include directory was not provided by find_package(Eigen3)")
endif()
set_target_properties(poseliblyj PROPERTIES
    CXX_STANDARD 14
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
    POSITION_INDEPENDENT_CODE ON
    FOLDER "third_party"
)
