cmake_minimum_required(VERSION 3.28)

# ---------------------------------------------------------------------------
# Platform paths, toolchain and CUDA setup
# Must come BEFORE project(): the toolchain file is read by project().
# Only CMAKE_HOST_* variables are available here (not MSVC or WIN32).
# Override any path with -D, e.g. -DCUDAToolkit_ROOT=/usr/local/cuda-12.8
# ---------------------------------------------------------------------------
if(CMAKE_HOST_WIN32)
    set(_default_cuda_root "C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v12.8")
    set(_default_vcpkg_toolchain "C:/dev/vcpkg/scripts/buildsystems/vcpkg.cmake")
    set(_nvcc_name "nvcc.exe")
    set(_default_with_colmap OFF)
else()
    set(_default_cuda_root "/usr/local/cuda-12.6")
    set(_default_vcpkg_toolchain "$ENV{HOME}/vcpkg/scripts/buildsystems/vcpkg.cmake")
    set(_nvcc_name "nvcc")
    set(_default_with_colmap ON)
    set(CAFFE2_USE_CUDNN 9)
endif()

set(CUDAToolkit_ROOT "${_default_cuda_root}" CACHE PATH "CUDA toolkit root")
set(CUDA_TOOLKIT_ROOT_DIR "${CUDAToolkit_ROOT}")
set(CMAKE_CUDA_COMPILER "${CUDAToolkit_ROOT}/bin/${_nvcc_name}" CACHE FILEPATH "CUDA compiler" FORCE)

# A toolchain passed with -DCMAKE_TOOLCHAIN_FILE=... takes priority
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE AND EXISTS "${_default_vcpkg_toolchain}")
    set(CMAKE_TOOLCHAIN_FILE "${_default_vcpkg_toolchain}" CACHE STRING "Vcpkg toolchain file")
endif()

# NVIDIA compute capability 7.5
if(NOT CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES "75" CACHE STRING "CUDA compute capability" FORCE)
endif()
set(TORCH_CUDA_ARCH_LIST "7.5")

project(Reconstruct3D LANGUAGES C CXX)

# Default to Release for single-config generators such as Ninja and Makefiles
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(MSVC)
    # Restricted to C/C++ so the flag is never passed to nvcc
    add_compile_options("$<$<COMPILE_LANGUAGE:C,CXX>:/utf-8>")
endif()

# ---------------------------------------------------------------------------
# Dependencies
# ---------------------------------------------------------------------------
# The Open3D package layout differs between the two platforms
if(NOT DEFINED Open3D_DIR)
    if(WIN32)
        set(Open3D_DIR "${CMAKE_SOURCE_DIR}/external/open3d/CMake")
    else()
        set(Open3D_DIR "${CMAKE_SOURCE_DIR}/external/open3d/lib/cmake/Open3D")
    endif()
endif()

find_package(OpenCV CONFIG REQUIRED)
find_package(Open3D REQUIRED)
find_package(nlohmann_json QUIET)
find_package(glog CONFIG QUIET)
find_package(colmap CONFIG QUIET)

# colmap is optional; it is not required to build or test the I/O layer
option(RECONSTRUCT3D_WITH_COLMAP "Link colmap if it is found" ${_default_with_colmap})
if(RECONSTRUCT3D_WITH_COLMAP)

endif()

if(NOT DEFINED Open3D_ROOT)
    get_filename_component(_open3d_config_dir "${Open3D_DIR}" ABSOLUTE)
    foreach(_candidate
            "${_open3d_config_dir}/.."
            "${_open3d_config_dir}/../.."
            "${_open3d_config_dir}/../../..")
        if(EXISTS "${_candidate}/bin/Open3D.dll"
                OR EXISTS "${_candidate}/lib/Open3D.lib"
                OR EXISTS "${_candidate}/lib/libOpen3D.so"
                OR EXISTS "${_candidate}/lib/libOpen3D.dylib")
            set(Open3D_ROOT "${_candidate}")
            break()
        endif()
    endforeach()
endif()
add_definitions(-DDATASETS_DIR="${CMAKE_SOURCE_DIR}/datasets/")
add_definitions(-DOUTPUT_DIR="${CMAKE_SOURCE_DIR}/output/")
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
        src/io/ioservice.cpp)
target_include_directories(Reconstruct3DIO PUBLIC
        "${PROJECT_SOURCE_DIR}/include"
        "${PROJECT_SOURCE_DIR}/src"
        "${PROJECT_SOURCE_DIR}/src/io"
        "${PROJECT_SOURCE_DIR}/external/third_party")
target_link_libraries(Reconstruct3DIO PUBLIC Open3D::Open3D ${OpenCV_LIBS})
if(nlohmann_json_FOUND)
    target_link_libraries(Reconstruct3DIO PUBLIC nlohmann_json::nlohmann_json)
else()
    target_compile_definitions(Reconstruct3DIO PUBLIC HAVE_NLOHMANN_JSON=0)
endif()

# ---------------------------------------------------------------------------
# Application
# ---------------------------------------------------------------------------
add_executable(Reconstruct3D src/gui/main.cpp)
target_link_libraries(Reconstruct3D PRIVATE Reconstruct3DIO)
if(TARGET colmap::colmap)
    target_link_libraries(Reconstruct3D PRIVATE colmap::colmap)
endif()
if(TARGET glog::glog)
    target_link_libraries(Reconstruct3D PRIVATE glog::glog)
endif()
target_compile_definitions(Reconstruct3D PRIVATE
    GLOG_USE_GLOG_EXPORT
    GLOG_NO_ABBREVIATED_SEVERITIES
    GOOGLE_STRIP_GLOG)

# ---------------------------------------------------------------------------
# Tests (require a C++ compiler; no external test framework)
# ---------------------------------------------------------------------------
enable_testing()
add_executable(io_tests tests/io_tests.cpp external/third_party/doctest.cpp
        include/ImageProcessing/ImageHandler.h)
target_link_libraries(io_tests PRIVATE Reconstruct3DIO)
target_include_directories(io_tests PRIVATE "${PROJECT_SOURCE_DIR}/tests")
add_test(NAME io_tests COMMAND io_tests)

# ---------------------------------------------------------------------------
# Runtime files
# ---------------------------------------------------------------------------
# Resources are in bin/ in the Windows package and share/ in the Linux one
if(WIN32)
    set(_resource_subdir "bin/resources")
else()
    set(_resource_subdir "share/resources")
endif()

if(DEFINED Open3D_RESOURCE_DIR AND EXISTS "${Open3D_RESOURCE_DIR}")
    set(_open3d_resources "${Open3D_RESOURCE_DIR}")
elseif(DEFINED Open3D_ROOT AND EXISTS "${Open3D_ROOT}/${_resource_subdir}")
    set(_open3d_resources "${Open3D_ROOT}/${_resource_subdir}")
else()
    set(_open3d_resources "${CMAKE_SOURCE_DIR}/external/open3d/${_resource_subdir}")
endif()

if(EXISTS "${_open3d_resources}")
    file(COPY "${_open3d_resources}"
            DESTINATION "${CMAKE_SOURCE_DIR}/external/open3d/lib")

    add_custom_command(TARGET Reconstruct3D POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${_open3d_resources}"
            "$<TARGET_FILE_DIR:Reconstruct3D>/resources"
            VERBATIM)
else()
    message(WARNING "Open3D resources not found at ${_open3d_resources}")
endif()

# Copy the Open3D (and TBB) runtime libraries next to each executable
function(reconstruct3d_deploy_open3d target)
    if(NOT TARGET Open3D::Open3D)
        return()
    endif()

    set(_dlls "")
    set(_libs "$<TARGET_LINKER_FILE:Open3D::Open3D>")

    get_target_property(_open3d_type Open3D::Open3D TYPE)
    if(NOT _open3d_type STREQUAL "STATIC_LIBRARY")
        list(APPEND _dlls "$<TARGET_FILE:Open3D::Open3D>")
    endif()

    if(TARGET Open3D::tbb)
        get_target_property(_tbb_type Open3D::tbb TYPE)
        list(APPEND _libs "$<TARGET_LINKER_FILE:Open3D::tbb>")
        if(NOT _tbb_type STREQUAL "STATIC_LIBRARY")
            list(APPEND _dlls "$<TARGET_FILE:Open3D::tbb>")
        endif()
    endif()

    foreach(_dll IN LISTS _dlls)
        add_custom_command(TARGET ${target} POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${_dll}" "$<TARGET_FILE_DIR:${target}>"
                VERBATIM)
    endforeach()

    foreach(_lib IN LISTS _libs)
        add_custom_command(TARGET ${target} POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E make_directory
                "$<TARGET_FILE_DIR:${target}>/lib"
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${_lib}" "$<TARGET_FILE_DIR:${target}>/lib"
                VERBATIM)
    endforeach()
endfunction()

reconstruct3d_deploy_open3d(Reconstruct3D)
reconstruct3d_deploy_open3d(io_tests)