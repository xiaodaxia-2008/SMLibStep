find_package(vsg CONFIG REQUIRED)
find_package(raven CONFIG REQUIRED)

add_executable(smlib_step_viewer
    main.cpp
    vsg_viewer.hpp
    vsg_viewer.cpp
)

target_include_directories(smlib_step_viewer PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${USD_BREP_ROOT}/source/SMLib/inc"
    "${USD_BREP_ROOT}/source/SM_API/inc"
)

target_compile_definitions(smlib_step_viewer PRIVATE NOMINMAX)
if(MSVC)
    target_compile_definitions(smlib_step_viewer PRIVATE _DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR)
    target_compile_options(smlib_step_viewer PRIVATE /W3 /utf-8 /wd4244 /wd4305 /wd4267)
else()
    target_compile_options(smlib_step_viewer PRIVATE -Wall -Wextra)
endif()

target_link_libraries(smlib_step_viewer PRIVATE
    SMLibStep
    raven::raven
    vsg::vsg
)

set_target_properties(smlib_step_viewer PROPERTIES
    OUTPUT_NAME "SMLibStepViewer"
)
