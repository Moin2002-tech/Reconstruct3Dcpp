cmake_minimum_required(VERSION 3.28)

set(CUDAToolkit_ROOT "/usr/local/cuda-12.6" CACHE PATH "CUDA toolkit root")
set(CMAKE_CUDA_COMPILER "${CUDAToolkit_ROOT}/bin/nvcc" CACHE FILEPATH "CUDA compiler" FORCE)

project(Reconstruct3D LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(Open3D_DIR "${CMAKE_SOURCE_DIR}/external/open3d/lib/cmake/Open3D")

find_package(OpenCV CONFIG REQUIRED)
find_package(Open3D REQUIRED)
find_package(nlohmann_json QUIET)

# colmap is an optional heavy dependency; it is not required to build or test
# the I/O layer. Link it only when a configuration is available.
find_package(colmap CONFIG QUIET)


# ---------------------------------------------------------------------------
# I/O library (public include/ headers + private src/io implementation)
# ---------------------------------------------------------------------------
add_library(Reconstruct3DIO
    include/io/types.h
    include/io/iowriter.h
    include/io/registry.h
    include/io/ioservice.h
    include/io/io_util.h
    src/io/io_util.cpp
    src/io/registry.cpp
    src/io/registry_build.cpp
    src/io/ply_writer.cpp
    src/io/obj_stl_writer.cpp
    src/io/trajectory_writer.cpp
    src/io/report_writer.cpp
    src/io/calibration_reader.cpp
    src/io/ioservice.cpp
)
target_include_directories(Reconstruct3DIO PUBLIC
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/src/io
    ${PROJECT_SOURCE_DIR}/external/third_party
)
target_link_libraries(Reconstruct3DIO
    PUBLIC Open3D::Open3D ${OpenCV_LIBS}
)
if(nlohmann_json_FOUND)
    target_link_libraries(Reconstruct3DIO PUBLIC nlohmann_json::nlohmann_json)
else()
    target_compile_definitions(Reconstruct3DIO PUBLIC HAVE_NLOHMANN_JSON=0)
endif()

add_executable(Reconstruct3D
        src/gui/main.cpp
)
target_link_libraries(Reconstruct3D PRIVATE Reconstruct3DIO)
if(TARGET colmap::colmap)
    target_link_libraries(Reconstruct3D PRIVATE colmap::colmap)
endif()

# ---------------------------------------------------------------------------
# Tests (require a C++ compiler; no external test framework)
# ---------------------------------------------------------------------------
enable_testing()
add_executable(io_tests tests/io_tests.cpp external/third_party/doctest.cpp)
target_link_libraries(io_tests PRIVATE Reconstruct3DIO)
target_include_directories(io_tests PRIVATE
    ${PROJECT_SOURCE_DIR}/tests
    ${PROJECT_SOURCE_DIR}/src/io
    ${PROJECT_SOURCE_DIR}/external/third_party
)
add_test(NAME io_tests COMMAND io_tests)


file(COPY ${CMAKE_SOURCE_DIR}/external/open3d/share/resources
        DESTINATION ${CMAKE_SOURCE_DIR}/external/open3d/lib)

add_custom_command(TARGET Reconstruct3D POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory
        ${CMAKE_SOURCE_DIR}/external/open3d/share/resources
        $<TARGET_FILE_DIR:Reconstruct3D>/resources)