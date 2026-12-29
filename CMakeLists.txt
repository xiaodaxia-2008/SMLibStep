cmake_minimum_required(VERSION 3.20)

# Default to embedded debug info (/Z7) on MSVC before project() so try_compile never hits mspdbsrv C1902
if(WIN32 AND NOT DEFINED CMAKE_MSVC_DEBUG_INFORMATION_FORMAT)
    set(CMAKE_POLICY_DEFAULT_CMP0141 NEW)
    set(CMAKE_MSVC_DEBUG_INFORMATION_FORMAT "Embedded" CACHE STRING "MSVC debug info format")
endif()

# Default vcpkg manifest triplet to static libraries with dynamic CRT (/MD) on Windows
if(WIN32 AND NOT DEFINED VCPKG_TARGET_TRIPLET)
    set(VCPKG_TARGET_TRIPLET "x64-windows-static-md" CACHE STRING "vcpkg target triplet")
endif()

project(SMLibStep VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Output all build artifacts to standard bin/ and lib/ directories
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

include(GNUInstallDirs)
include(CMake/CPM.cmake)

option(SMLIB_STEP_BUILD_TESTS "Build SMLibStep doctest suite and fetch step.parts models" ON)
option(SMLIB_STEP_BUILD_VIEWER "Build simple STEP preview app using Raven and VSG" ON)

# ----------------------------------------------------------------------------
# Fetch usd-brep via CPM (only SMLib and SM_API are built)
# ----------------------------------------------------------------------------
CPMAddPackage(
    NAME usd_brep
    GIT_REPOSITORY https://github.com/NVIDIA-Omniverse/usd-brep.git
    GIT_TAG        f5aa90de99424f9beaec02f78cdcabbada3d2167
    GIT_SHALLOW    TRUE
    DOWNLOAD_ONLY  YES
)

set(USD_BREP_ROOT "${usd_brep_SOURCE_DIR}")

if(NOT EXISTS "${USD_BREP_ROOT}/source/SMLib/inc/SmBrep.h")
    message(FATAL_ERROR "Cannot find SMLib headers under '${USD_BREP_ROOT}/source/SMLib/inc'")
endif()

# ----------------------------------------------------------------------------
# Build ONLY SMLib and SM_API
# ----------------------------------------------------------------------------
file(GLOB SMLIB_SOURCES "${USD_BREP_ROOT}/source/SMLib/src/*.cpp")
file(GLOB SMAPI_SOURCES "${USD_BREP_ROOT}/source/SM_API/src/*.cpp")

add_library(SMLib SHARED ${SMLIB_SOURCES})
target_include_directories(SMLib PUBLIC
    "$<BUILD_INTERFACE:${USD_BREP_ROOT}/source/SMLib/inc>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/SMLib>"
)
target_compile_definitions(SMLib PRIVATE
    NOMINMAX
    SM_GRAPHICS_CALLBACKS=1
    NL_DEBUG_CODE
)
if(MSVC)
    target_compile_definitions(SMLib PRIVATE
        _DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR
        _SCL_SECURE_NO_WARNINGS
    )
    target_compile_options(SMLib PRIVATE /utf-8 /wd4244 /wd4305 /wd4267 /bigobj)
endif()
target_precompile_headers(SMLib PRIVATE "${USD_BREP_ROOT}/source/SMLib/inc/StdAfx.h")

add_library(SM_API SHARED ${SMAPI_SOURCES})
target_include_directories(SM_API PUBLIC
    "$<BUILD_INTERFACE:${USD_BREP_ROOT}/source/SM_API/inc>"
    "$<BUILD_INTERFACE:${USD_BREP_ROOT}/source/SMLib/inc>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/SM_API>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/SMLib>"
)
target_compile_definitions(SM_API PRIVATE
    NOMINMAX
    SM_GRAPHICS_CALLBACKS=1
    SM_API_EXPORTS
)
if(MSVC)
    target_compile_definitions(SM_API PRIVATE
        _DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR
        _SCL_SECURE_NO_WARNINGS
    )
    target_compile_options(SM_API PRIVATE /utf-8 /wd4244 /wd4305 /wd4267 /bigobj)
endif()
target_precompile_headers(SM_API PRIVATE "${USD_BREP_ROOT}/source/SM_API/inc/StdAfx.h")
target_link_libraries(SM_API PUBLIC SMLib)

# ----------------------------------------------------------------------------
# SMLibStep library (modular Part 21 + assembly + colors + Part 42 import/export)
# ----------------------------------------------------------------------------
add_library(SMLibStep
    src/tokenizer.cpp
    src/parser.cpp
    src/header.cpp
    src/entities.cpp
    src/units.cpp
    src/assembly.cpp
    src/colors.cpp
    src/step_import.cpp
    src/step_export.cpp
)
target_include_directories(SMLibStep
    PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
        "${USD_BREP_ROOT}/source/SMLib/inc"
        "${USD_BREP_ROOT}/source/SM_API/inc"
)
target_compile_definitions(SMLibStep PRIVATE NOMINMAX)
if(BUILD_SHARED_LIBS)
    target_compile_definitions(SMLibStep PRIVATE SMLIB_STEP_EXPORTS)
else()
    target_compile_definitions(SMLibStep PUBLIC SMLIB_STEP_STATIC)
endif()
if(MSVC)
    target_compile_definitions(SMLibStep PRIVATE _DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR)
    target_compile_options(SMLibStep PRIVATE /utf-8 /wd4244 /wd4305 /wd4267)
endif()
target_link_libraries(SMLibStep PUBLIC SMLib SM_API)

# ----------------------------------------------------------------------------
# Install & CPS package export (CMake 4.3+)
# ----------------------------------------------------------------------------
install(TARGETS SMLib SM_API SMLibStep
    EXPORT SMLibStep-targets
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)

install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/"
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(DIRECTORY "${USD_BREP_ROOT}/source/SMLib/inc/"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/SMLib"
    FILES_MATCHING
        PATTERN "*.h"
        PATTERN "*.hpp"
        PATTERN "*.inl"
)
install(DIRECTORY "${USD_BREP_ROOT}/source/SM_API/inc/"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/SM_API"
    FILES_MATCHING
        PATTERN "*.h"
        PATTERN "*.hpp"
        PATTERN "*.inl"
)

if(CMAKE_VERSION VERSION_GREATER_EQUAL 4.3)
    install(PACKAGE_INFO SMLibStep
        EXPORT SMLibStep-targets
        VERSION ${PROJECT_VERSION}
    )
    export(PACKAGE_INFO SMLibStep
        EXPORT SMLibStep-targets
        VERSION ${PROJECT_VERSION}
    )
endif()

# ----------------------------------------------------------------------------
# Tests (doctest via vcpkg manifest mode; optional local step.parts)
# ----------------------------------------------------------------------------
if(SMLIB_STEP_BUILD_TESTS)
    find_package(doctest CONFIG REQUIRED)

    enable_testing()

    function(smlib_step_add_test TARGET_NAME SOURCE_FILE)
        add_executable(${TARGET_NAME}
            tests/test_main.cpp
            ${SOURCE_FILE}
        )
        target_link_libraries(${TARGET_NAME} PRIVATE SMLibStep doctest::doctest)
        target_include_directories(${TARGET_NAME} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/tests")
        target_compile_definitions(${TARGET_NAME} PRIVATE NOMINMAX)
        if(MSVC)
            target_compile_options(${TARGET_NAME} PRIVATE /utf-8)
        endif()
        add_test(NAME ${TARGET_NAME} COMMAND ${TARGET_NAME})
    endfunction()

    smlib_step_add_test(test_p21 tests/test_p21.cpp)
    target_include_directories(test_p21 PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
    smlib_step_add_test(test_primitives tests/test_primitives.cpp)

    set(SMLIB_STEP_MODELS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../step-models" CACHE PATH
        "Directory containing local STEP regression models")
    smlib_step_add_test(test_step_models tests/test_step_models.cpp)
    target_compile_definitions(test_step_models PRIVATE
        STEP_MODELS_DIR="${SMLIB_STEP_MODELS_DIR}"
    )

    set(SMLIB_STEP_PARTS_DIR "" CACHE PATH "Optional path to local step.parts repository")
    if(SMLIB_STEP_PARTS_DIR AND EXISTS "${SMLIB_STEP_PARTS_DIR}")
        message(STATUS "Enabling step.parts tests from: ${SMLIB_STEP_PARTS_DIR}")
        smlib_step_add_test(test_step_parts tests/test_step_parts.cpp)
        target_compile_definitions(test_step_parts PRIVATE
            STEP_PARTS_DIR="${SMLIB_STEP_PARTS_DIR}"
        )

        # SMLib's global SmContext is not thread-safe (see SmApiGeneral.h), so shard
        # step.parts across multiple worker processes for safe parallel CTest execution.
        set(SMLIB_STEP_PARTS_SHARDS 8 CACHE STRING "Number of parallel worker shards for test_step_parts")
        if(SMLIB_STEP_PARTS_SHARDS GREATER 1)
            set_tests_properties(test_step_parts PROPERTIES DISABLED TRUE)
            math(EXPR _last_shard "${SMLIB_STEP_PARTS_SHARDS} - 1")
            foreach(_shard RANGE 0 ${_last_shard})
                set(_shard_name "test_step_parts_${_shard}")
                add_test(NAME ${_shard_name} COMMAND test_step_parts)
                set_tests_properties(${_shard_name} PROPERTIES
                    ENVIRONMENT "SMLIB_STEP_SHARD_INDEX=${_shard};SMLIB_STEP_SHARD_COUNT=${SMLIB_STEP_PARTS_SHARDS}"
                    LABELS "step_parts"
                )
            endforeach()
        endif()
    else()
        message(STATUS "Skipping step.parts tests (set SMLIB_STEP_PARTS_DIR to an existing directory to enable)")
    endif()
endif()

# ----------------------------------------------------------------------------
# Simple STEP preview app (Raven + VulkanSceneGraph)
# ----------------------------------------------------------------------------
if(SMLIB_STEP_BUILD_VIEWER)
    add_subdirectory(viewer)
endif()
