// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "step_p21.h"

#include <cstdint>
#include <unordered_map>

namespace smlib_step
{

struct ColorRGBA
{
    float r = 0.7f;
    float g = 0.7f;
    float b = 0.7f;
    float a = 1.0f;
};

/// Extracts per-STEP-entity RGBA colors from STYLED_ITEM, PRESENTATION_STYLE_ASSIGNMENT,
/// SURFACE_STYLE_*, FILL_AREA_STYLE_*, COLOUR_RGB, and DRAUGHTING_PRE_DEFINED_COLOUR.
SMLIB_STEP_API std::unordered_map<int64_t, ColorRGBA> ExtractStepColors(const p21::Model& model);

} // namespace smlib_step
