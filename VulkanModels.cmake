# Build the inference code for the target ABI even when ImageProcess_LYJ comes from an SDK.
include("${CMAKE_CURRENT_LIST_DIR}/thirdParty/lightglue_vulkan/cmake/Vulkan.cmake")

function(slam_build_vulkan_models)
    set(models Aliked)
    if(LGVK_BUILD_PACKAGES)
        list(APPEND models SuperPoint LightGlue XFeat)
    endif()
    string(TOLOWER "${models}" LGVK_SOURCE_MODELS)
    set(LGVK_BUILD_PACKAGES ON)
    add_subdirectory("${CMAKE_CURRENT_FUNCTION_LIST_DIR}/thirdParty/lightglue_vulkan")

    if(BUILD_TESTING AND NOT ANDROID AND NOT IOS)
        foreach(model IN LISTS models)
            string(TOLOWER "${model}" name)
            add_executable(vulkan_${name}
                "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/thirdParty/lightglue_vulkan/examples/${name}.cpp")
            target_link_libraries(vulkan_${name} PRIVATE ${model}Vulkan::${model}Vulkan)
            set_target_properties(vulkan_${name} PROPERTIES FOLDER "example")
            add_test(NAME vulkan_${name} COMMAND vulkan_${name})
        endforeach()
    endif()
endfunction()
slam_build_vulkan_models()

# The pipeline also needs the pose-guided matching shader, outside the public ALIKED API.
if(SLAM_LYJ_WITH_VULKAN_ALIKED)
    set(model_source "${CMAKE_CURRENT_LIST_DIR}/thirdParty/lightglue_vulkan")
    set(shaders "${model_source}/shaders")
    set(assets "${SLAM_LYJ_RUNTIME_DIR}/aliked")
    set(guided_shader "${CMAKE_CURRENT_BINARY_DIR}/ImageProcess_LYJ/xguided.spv")
    set(score_shader "${CMAKE_CURRENT_BINARY_DIR}/ImageProcess_LYJ/xscore.spv")
    add_custom_command(OUTPUT "${guided_shader}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${CMAKE_CURRENT_BINARY_DIR}/ImageProcess_LYJ"
        COMMAND "${GLSLC}" --target-env=vulkan1.0 -O "${shaders}/xguided.comp" -o "${guided_shader}"
        DEPENDS "${shaders}/xguided.comp" "${shaders}/xfeat.glsl" "${shaders}/xmatch.glsl"
        VERBATIM)
    add_custom_command(OUTPUT "${score_shader}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${CMAKE_CURRENT_BINARY_DIR}/ImageProcess_LYJ"
        COMMAND "${GLSLC}" --target-env=vulkan1.0 -O "${shaders}/xscore.comp" -o "${score_shader}"
        DEPENDS "${shaders}/xscore.comp" "${shaders}/common.glsl"
        VERBATIM)
    add_custom_target(aliked_assets
        COMMAND "${CMAKE_COMMAND}" -E copy_directory
            "$<TARGET_FILE_DIR:AlikedVulkan>/$<TARGET_PROPERTY:AlikedVulkan,LGVK_RESOURCE_FOLDER>" "${assets}"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${guided_shader}" "${score_shader}" "${model_source}/models/LICENSE" "${assets}"
        DEPENDS AlikedVulkan "${guided_shader}" "${score_shader}" VERBATIM)
    install(DIRECTORY "${assets}" DESTINATION bin)
endif()
