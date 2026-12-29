// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

class SmBrep;
class SmContext;
class SmCurve;

#if defined(_WIN32) || defined(__CYGWIN__)
#  if defined(SMLIB_STEP_EXPORTS)
#    define SMLIB_STEP_API __declspec(dllexport)
#  elif defined(SMLIB_STEP_STATIC)
#    define SMLIB_STEP_API
#  else
#    define SMLIB_STEP_API __declspec(dllimport)
#  endif
#else
#  if defined(SMLIB_STEP_EXPORTS)
#    define SMLIB_STEP_API __attribute__((visibility("default")))
#  else
#    define SMLIB_STEP_API
#  endif
#endif

namespace smlib_step
{

enum class LengthUnit
{
    Millimetre, // mm (.MILLI., .METRE.)
    Metre       // m  ($, .METRE.)
};

struct ImportOptions
{
    /// Target length unit after converting from file units (default: millimetres).
    LengthUnit target_unit = LengthUnit::Millimetre;

    /// If true, run SMLib's internal healer after MakeTopologyFromData.
    bool heal = true;

    /// If true, rebuild UV trim curves from 3D edge curves and face surfaces.
    bool rebuild_uv_trim_curves = true;
};

struct Color
{
    float r = 0.0f;
    float g = 0.0f;
    float b = 0.0f;
    float a = 1.0f;
    bool valid = false;
};

struct BodyAppearance
{
    std::string name;                    // Body/shell name (falls back to owning PRODUCT name/id)
    std::string product_name;            // Owning PRODUCT name/id if available
    Color color;                         // Body/shell-level default color (valid=false if unspecified)
    std::vector<Color> face_colors;      // Per-face color overrides aligned with brep->GetFaces()
    std::vector<std::string> face_names; // Per-face ADVANCED_FACE names aligned with brep->GetFaces()
    std::vector<uint8_t> face_flipped;   // Non-zero for open-shell analytic faces whose STEP same_sense=false could not be flipped in-place
};

struct FreeCurve
{
    std::string name;         // Edge/curve name (falls back to set/model/product name)
    std::string product_name; // Owning PRODUCT name/id if available
    std::string group_name;   // Owning CONNECTED_EDGE_SET / GEOMETRIC_CURVE_SET / GEOMETRIC_SET name
    SmCurve* curve = nullptr; // Caller owns (delete)
    Color color;              // Resolved STEP CURVE_STYLE color (valid=false if unspecified)
};

struct FreePoint
{
    std::string name;                         // Point name (falls back to set/product name)
    std::string product_name;                 // Owning PRODUCT name/id if available
    std::array<double, 3> position{0, 0, 0};  // Scaled 3D position (in target_unit)
    Color color;                              // Resolved STEP POINT_STYLE color (valid=false if unspecified)
};

struct ImportResult
{
    bool ok = false;
    std::string error;
    std::vector<std::string> warnings;
    std::vector<SmBrep*> breps;              // Caller owns each SmBrep* (delete via SmContext/delete)
    std::vector<BodyAppearance> appearances; // Parallel to breps
    std::vector<FreeCurve> free_curves;      // Caller owns each FreeCurve::curve (delete)
    std::vector<FreePoint> free_points;      // Free 3D points (CARTESIAN_POINT / VERTEX_POINT)
    size_t entity_count = 0;
    size_t solid_count = 0;
    size_t shell_count = 0;
};

struct ExportOptions
{
    std::string name = "SMLibModel";
    std::string schema = "AUTOMOTIVE_DESIGN";
    std::string author = "SMLibStep";
    std::string organization = "SMLibStep";
    LengthUnit unit = LengthUnit::Millimetre;
    bool write_analytics = true;     // false = export surfaces/curves as BSpline
};

struct ExportResult
{
    bool ok = false;
    std::string error;
    std::string content; // populated by WriteStepString
    size_t entity_count = 0;
    size_t face_count = 0;
    size_t edge_count = 0;
    size_t vertex_count = 0;
};

/// Import one or more SmBrep bodies from a STEP (ISO 10303-21) string view.
/// Uses SmApiGetOrCreateContext() when context is nullptr.
SMLIB_STEP_API ImportResult ReadStepString(std::string_view content,
                            const ImportOptions& opts = {},
                            SmContext* context = nullptr);

/// Import one or more SmBrep bodies from a STEP file path.
SMLIB_STEP_API ImportResult ReadStepFile(const std::filesystem::path& path,
                          const ImportOptions& opts = {},
                          SmContext* context = nullptr);

/// Export a single SmBrep to a STEP (ISO 10303-21 AP214/AP242) string.
SMLIB_STEP_API ExportResult WriteStepString(const SmBrep* brep,
                             const ExportOptions& opts = {},
                             SmContext* context = nullptr);

/// Export a single SmBrep to a STEP file path.
SMLIB_STEP_API ExportResult WriteStepFile(const SmBrep* brep,
                           const std::filesystem::path& path,
                           const ExportOptions& opts = {},
                           SmContext* context = nullptr);

} // namespace smlib_step
