// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

class SmBrep;
class SmContext;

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

struct ImportResult
{
    bool ok = false;
    std::string error;
    std::vector<std::string> warnings;
    std::vector<SmBrep*> breps; // Caller owns each SmBrep* (delete via SmContext/delete)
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
ImportResult ReadStepString(std::string_view content,
                            const ImportOptions& opts = {},
                            SmContext* context = nullptr);

/// Import one or more SmBrep bodies from a STEP file path.
ImportResult ReadStepFile(const std::filesystem::path& path,
                          const ImportOptions& opts = {},
                          SmContext* context = nullptr);

/// Export a single SmBrep to a STEP (ISO 10303-21 AP214/AP242) string.
ExportResult WriteStepString(const SmBrep* brep,
                             const ExportOptions& opts = {},
                             SmContext* context = nullptr);

/// Export a single SmBrep to a STEP file path.
ExportResult WriteStepFile(const SmBrep* brep,
                           const std::filesystem::path& path,
                           const ExportOptions& opts = {},
                           SmContext* context = nullptr);

} // namespace smlib_step
