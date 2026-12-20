include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(LGVK_CHECKPOINT_DIR "" CACHE PATH "Optional root containing SP_LG and XFEAT checkpoints")
set(package_root "${CMAKE_CURRENT_BINARY_DIR}/packages/$<CONFIG>")
add_custom_target(vulkan_packages)

function(lgvk_package package model license)
    set(resources ${ARGN})
    foreach(kernel IN LISTS ${model}_kernels)
        list(APPEND resources "${CMAKE_CURRENT_BINARY_DIR}/bin/${kernel}.spv")
    endforeach()
    add_library(${package} SHARED runtime.cpp $<TARGET_OBJECTS:lgvk_${model}>)
    add_library(${package}::${package} ALIAS ${package})
    if(IOS)
        set(resource_folder Models)
        set_target_properties(${package} PROPERTIES FRAMEWORK TRUE
            MACOSX_FRAMEWORK_IDENTIFIER "org.slamlyj.${package}")
        set_source_files_properties(${resources} PROPERTIES MACOSX_PACKAGE_LOCATION "Resources/${resource_folder}")
        target_sources(${package} PRIVATE ${resources})
        add_dependencies(${package} lgvk_shaders)
    else()
        set(resource_folder "${package}")
        set(output_dir "$<TARGET_FILE_DIR:${package}>/${resource_folder}")
        add_custom_target(${package}_resources
            COMMAND "${CMAKE_COMMAND}" -E make_directory "${output_dir}"
            COMMAND "${CMAKE_COMMAND}" -E copy_if_different ${resources} "${output_dir}"
            DEPENDS ${ARGN} VERBATIM)
        add_dependencies(${package}_resources lgvk_shaders)
        add_dependencies(${package} ${package}_resources)
    endif()
    set_property(TARGET ${package} PROPERTY LGVK_RESOURCE_FOLDER "${resource_folder}")
    target_compile_features(${package} PRIVATE cxx_std_17)
    target_compile_definitions(${package} PRIVATE LGVK_PACKAGE_NAME="${package}" LGVK_RESOURCE_FOLDER="${resource_folder}")
    target_link_libraries(${package} PRIVATE Vulkan::Vulkan Threads::Threads ${CMAKE_DL_LIBS})
    set_target_properties(${package} PROPERTIES CXX_VISIBILITY_PRESET hidden)
    target_include_directories(${package} INTERFACE
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>"
        "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")

    set(config_dir "${CMAKE_INSTALL_LIBDIR}/cmake/${package}")
    set(doc_dir "${CMAKE_INSTALL_DATADIR}/${package}")
    if(IOS)
        set(resource_dir "${CMAKE_INSTALL_LIBDIR}/${package}.framework/${resource_folder}")
    elseif(ANDROID)
        set(resource_dir "assets/${package}")
    elseif(WIN32)
        set(resource_dir "${CMAKE_INSTALL_BINDIR}/${package}")
    else()
        set(resource_dir "${CMAKE_INSTALL_LIBDIR}/${package}")
    endif()
    configure_package_config_file(cmake/ModelConfig.cmake.in
        "${CMAKE_CURRENT_BINARY_DIR}/${package}Config.cmake"
        INSTALL_DESTINATION "${config_dir}" PATH_VARS resource_dir)
    write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/${package}ConfigVersion.cmake"
        VERSION "${PROJECT_VERSION}" COMPATIBILITY SameMajorVersion)
    install(TARGETS ${package} EXPORT ${package}Targets
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT ${package}
        FRAMEWORK DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT ${package}
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT ${package}
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT ${package})
    install(EXPORT ${package}Targets NAMESPACE ${package}::
        DESTINATION "${config_dir}" COMPONENT ${package})
    install(FILES "${CMAKE_CURRENT_BINARY_DIR}/${package}Config.cmake"
                  "${CMAKE_CURRENT_BINARY_DIR}/${package}ConfigVersion.cmake"
            DESTINATION "${config_dir}" COMPONENT ${package})
    set(build_config "${CMAKE_BINARY_DIR}/${config_dir}")
    set(LGVK_BUILD_TREE ON)
    export(EXPORT ${package}Targets NAMESPACE ${package}:: FILE "${build_config}/${package}Targets.cmake")
    configure_package_config_file(cmake/ModelConfig.cmake.in
        "${build_config}/${package}Config.cmake" INSTALL_DESTINATION "${config_dir}")
    configure_file("${CMAKE_CURRENT_BINARY_DIR}/${package}ConfigVersion.cmake"
        "${build_config}/${package}ConfigVersion.cmake" COPYONLY)
    install(FILES lgvk/types.h lgvk/${model}.h
            DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/lgvk" COMPONENT ${package})
    if(NOT IOS)
        install(FILES ${resources} DESTINATION "${resource_dir}" COMPONENT ${package})
    endif()
    install(FILES "${license}" DESTINATION "${doc_dir}" RENAME LICENSE.txt COMPONENT ${package})

    configure_file(cmake/Example.cmake.in "${package}-example/CMakeLists.txt" @ONLY)
    configure_file(cmake/Usage.md.in "${package}-example/README.md" @ONLY)
    install(FILES "${CMAKE_CURRENT_BINARY_DIR}/${package}-example/README.md"
            DESTINATION "${doc_dir}" COMPONENT ${package})
    if(NOT model STREQUAL "lightglue")
        install(FILES examples/image.h DESTINATION "${doc_dir}/example" COMPONENT ${package})
    endif()
    install(FILES "${CMAKE_CURRENT_BINARY_DIR}/${package}-example/CMakeLists.txt" examples/${model}.cpp
            DESTINATION "${doc_dir}/example" COMPONENT ${package})

    add_custom_target(package_${package}
        COMMAND "${CMAKE_COMMAND}" --install "${CMAKE_BINARY_DIR}"
                --config "$<CONFIG>" --component ${package} --prefix "${package_root}/${package}"
        COMMAND "${CMAKE_COMMAND}" -E chdir "${package_root}" "${CMAKE_COMMAND}"
                "-Dmanifest=${CMAKE_BINARY_DIR}/install_manifest_${package}.txt"
                "-Darchive=${package}-${PROJECT_VERSION}.zip"
                -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/Archive.cmake"
        DEPENDS ${package}
        VERBATIM)
    add_dependencies(vulkan_packages package_${package})
endfunction()

if(superpoint IN_LIST LGVK_SOURCE_MODELS)
    lgvk_weight(weights superpoint.spvk "${LGVK_CHECKPOINT_DIR}/SP_LG/weights/superpoint_v1.pth" --extractor)
    lgvk_package(SuperPointVulkan superpoint models/LICENSE-SuperPoint.txt "${weights}")
endif()
if(lightglue IN_LIST LGVK_SOURCE_MODELS)
    lgvk_weight(weights superpoint.lgvk "${LGVK_CHECKPOINT_DIR}/SP_LG/weights/superpoint_lightglue.pth")
    lgvk_package(LightGlueVulkan lightglue models/LICENSE-LightGlue.txt "${weights}")
endif()
if(xfeat IN_LIST LGVK_SOURCE_MODELS)
    lgvk_weight(weights xfeat.xfvk "${LGVK_CHECKPOINT_DIR}/XFEAT/weights/xfeat.pt" --xfeat)
    lgvk_package(XFeatVulkan xfeat models/LICENSE-XFeat.txt "${weights}")
endif()
if(aliked IN_LIST LGVK_SOURCE_MODELS)
    lgvk_weight(t16_weights aliked-t16.avk "")
    lgvk_weight(n16_weights aliked-n16.avk "")
    lgvk_package(AlikedVulkan aliked models/LICENSE "${t16_weights}" "${n16_weights}")
endif()
