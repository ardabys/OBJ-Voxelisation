cmake_minimum_required(VERSION 3.20)

project(cgal_obj_voxelizer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(CGAL REQUIRED)

add_executable(voxelize_obj
    src/main.cpp
)

target_link_libraries(voxelize_obj PRIVATE CGAL::CGAL)

set(EXAMPLE_OBJ "${CMAKE_SOURCE_DIR}/Wellness_center_sama.obj")
if (EXISTS "${EXAMPLE_OBJ}")
    add_custom_target(voxelize_wellness_center
        COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_SOURCE_DIR}/output"
        COMMAND voxelize_obj
            "${EXAMPLE_OBJ}"
            "${CMAKE_SOURCE_DIR}/output/wellness_center_voxels.obj"
            --voxel-size 2.0
            --mode surface
            --max-cells 12000000
        DEPENDS voxelize_obj
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        COMMENT "Voxelizing Wellness_center_sama.obj to output/wellness_center_voxels.obj"
        VERBATIM
    )

    add_custom_target(voxelize_wellness_center_half
        COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_SOURCE_DIR}/output"
        COMMAND voxelize_obj
            "${EXAMPLE_OBJ}"
            "${CMAKE_SOURCE_DIR}/output/wellness_center_voxels_half.obj"
            --voxel-size 2.0
            --mode surface
            --half x-max
            --include-other-half
            --max-cells 12000000
        DEPENDS voxelize_obj
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        COMMENT "Voxelizing half of Wellness_center_sama.obj to output/wellness_center_voxels_half.obj"
        VERBATIM
    )

    add_custom_target(voxelize_wellness_center_cover
        COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_SOURCE_DIR}/output"
        COMMAND voxelize_obj
            --input "${EXAMPLE_OBJ}"
            --output "${CMAKE_SOURCE_DIR}/output/wellness_center_cover.obj"
            --voxel-size 2.0
            --mode surface
            --half x-max
            --cover-mode
            --transition-width 400.0
            --palette viridis
            --max-cells 12000000
        DEPENDS voxelize_obj
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        COMMENT "Generating MeshLab cover assets for Wellness_center_sama.obj"
        VERBATIM
    )
endif()

if (MSVC)
    target_compile_options(voxelize_obj PRIVATE /W4 /permissive-)
else()
    target_compile_options(voxelize_obj PRIVATE -Wall -Wextra -Wpedantic)
endif()
