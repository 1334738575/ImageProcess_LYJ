cmake_minimum_required(VERSION 3.20)
project(lightglue_vulkan VERSION 1.0.0 LANGUAGES CXX)

include(cmake/Vulkan.cmake)
find_package(Threads REQUIRED)

set(kernels)
set(shaders)
set(lightglue_kernels position linear rotary similarity softmax context norm confidence gather assignment)
set(superpoint_kernels first_conv conv detect normalize suppress sample)
set(matching_kernels xmatch xbest)
set(xfeat_kernels xfirst xconv xfuse xunfold xmaps xsuppress xsample ${matching_kernels})
set(aliked_kernels aconv apool afuse asample adesc ${matching_kernels})

option(LGVK_BUILD_EXAMPLE "Build the OpenCV C++ matching example" OFF)
option(LGVK_BUILD_PACKAGES "Build and install standalone Vulkan model packages" OFF)
set(LGVK_MODEL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/models" CACHE PATH "Prepacked Vulkan model weights")

# An offline build may supply already converted files instead of using PyTorch.
function(lgvk_weight result filename checkpoint)
    if(EXISTS "${LGVK_MODEL_DIR}/${filename}")
        set(path "${LGVK_MODEL_DIR}/${filename}")
    elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/models/${filename}")
        set(path "${CMAKE_CURRENT_SOURCE_DIR}/models/${filename}")
    elseif(NOT LGVK_CHECKPOINT_DIR OR NOT checkpoint OR NOT EXISTS "${checkpoint}")
        message(FATAL_ERROR "Missing ${filename}. Set LGVK_MODEL_DIR to the prepacked model directory.")
    else()
        find_package(Python3 REQUIRED COMPONENTS Interpreter)
        set(path "${CMAKE_CURRENT_BINARY_DIR}/packed/${filename}")
        add_custom_command(OUTPUT "${path}"
            COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/pack_weights.py"
                    ${ARGN} --checkpoint "${checkpoint}" --output "${path}"
            DEPENDS pack_weights.py "${checkpoint}"
            VERBATIM)
    endif()
    set(${result} "${path}" PARENT_SCOPE)
endfunction()

# Standalone builds and the original ALIKED backend also provide the combined library.
if(NOT DEFINED LGVK_SOURCE_MODELS OR LGVK_BUILD_EXAMPLE)
    set(object_models lightglue superpoint xfeat aliked)
    if(NOT DEFINED LGVK_SOURCE_MODELS)
        set(LGVK_SOURCE_MODELS ${object_models})
    endif()
    add_library(lightglue_vk SHARED runtime.cpp lightglue.h)
    target_include_directories(lightglue_vk PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>")
    target_compile_features(lightglue_vk PRIVATE cxx_std_17)
    list(APPEND kernels xguided)
else()
    set(object_models ${LGVK_SOURCE_MODELS})
endif()
foreach(model IN LISTS object_models)
    add_library(lgvk_${model} OBJECT ${model}.cpp lgvk/${model}.h)
    target_compile_features(lgvk_${model} PRIVATE cxx_std_17)
    target_compile_definitions(lgvk_${model} PRIVATE LGVK_BUILD)
    target_link_libraries(lgvk_${model} PRIVATE Vulkan::Vulkan Threads::Threads)
    set_target_properties(lgvk_${model} PROPERTIES POSITION_INDEPENDENT_CODE ON
        CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
    if(TARGET lightglue_vk)
        target_sources(lightglue_vk PRIVATE $<TARGET_OBJECTS:lgvk_${model}>)
    endif()
    list(APPEND kernels ${${model}_kernels})
endforeach()
list(REMOVE_DUPLICATES kernels)
foreach(kernel IN LISTS kernels)
    set(source "${CMAKE_CURRENT_SOURCE_DIR}/shaders/${kernel}.comp")
    set(binary "${CMAKE_CURRENT_BINARY_DIR}/bin/${kernel}.spv")
    if(kernel MATCHES "^a(conv|pool|fuse|sample|desc)$")
        set(includes shaders/aliked.glsl)
    elseif(kernel MATCHES "^x")
        set(includes shaders/xfeat.glsl shaders/xmatch.glsl)
    else()
        set(includes shaders/common.glsl shaders/superpoint.glsl shaders/reduce.glsl)
    endif()
    add_custom_command(OUTPUT "${binary}"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_CURRENT_BINARY_DIR}/bin"
        COMMAND "${GLSLC}" --target-env=vulkan1.0 -O "${source}" -o "${binary}"
        DEPENDS "${source}" ${includes} VERBATIM)
    list(APPEND shaders "${binary}")
    if(NOT CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR AND
       (kernel IN_LIST aliked_kernels OR kernel STREQUAL "xguided"))
        list(APPEND aliked_shaders "${binary}")
    endif()
endforeach()
add_custom_target(lgvk_shaders DEPENDS ${shaders})

if(TARGET lightglue_vk)
    target_link_libraries(lightglue_vk PRIVATE Vulkan::Vulkan Threads::Threads)
    if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR OR (LGVK_BUILD_EXAMPLE AND LGVK_BUILD_PACKAGES))
        set_target_properties(lightglue_vk PROPERTIES
            RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/bin/$<0:>"
            LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/bin/$<0:>")
        set(asset_dir "${CMAKE_CURRENT_BINARY_DIR}/bin")
    else()
        set(asset_dir "${CMAKE_RUNTIME_OUTPUT_DIRECTORY}")
        if(NOT asset_dir)
            set(asset_dir "${CMAKE_CURRENT_BINARY_DIR}")
        endif()
        if(CMAKE_CONFIGURATION_TYPES)
            string(APPEND asset_dir "/$<CONFIG>")
        endif()
        string(APPEND asset_dir "/aliked")
    endif()

    lgvk_weight(t16_weights aliked-t16.avk "")
    lgvk_weight(n16_weights aliked-n16.avk "")
    add_custom_target(lightglue_spirv
        COMMAND ${CMAKE_COMMAND} -E make_directory "${asset_dir}"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different ${aliked_shaders}
                "${t16_weights}" "${n16_weights}"
                "${CMAKE_CURRENT_SOURCE_DIR}/models/LICENSE" "${asset_dir}"
        VERBATIM)
    add_dependencies(lightglue_spirv lgvk_shaders)
    add_dependencies(lightglue_vk lightglue_spirv)
endif()

if(LGVK_BUILD_EXAMPLE)
    find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
    add_executable(match_frames match_frames.cpp)
    target_compile_features(match_frames PRIVATE cxx_std_17)
    target_link_libraries(match_frames PRIVATE lightglue_vk ${OpenCV_LIBS})
    set_target_properties(match_frames PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/bin/$<0:>")
    if(WIN32 AND TARGET opencv_world)
        add_custom_command(TARGET match_frames POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "$<TARGET_FILE:opencv_world>" "$<TARGET_FILE_DIR:match_frames>"
            VERBATIM)
    endif()
endif()

if(LGVK_BUILD_PACKAGES)
    include(cmake/ModelPackages.cmake)
endif()
