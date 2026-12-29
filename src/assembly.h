// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "step_p21.h"

#include <cstdint>
#include <optional>
#include <vector>

namespace smlib_step
{

/// Represents a parent -> child assembly link extracted from
/// CONTEXT_DEPENDENT_SHAPE_REPRESENTATION / REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION.
struct AssemblyLink
{
    int64_t parent_rep = 0;
    int64_t child_rep = 0;
    std::optional<int64_t> parent_item; // AXIS2_PLACEMENT_3D in parent_rep
    std::optional<int64_t> child_item;  // AXIS2_PLACEMENT_3D in child_rep
};

/// Extracts assembly hierarchy & placement transform links from a parsed Part 21 model.
SMLIB_STEP_API std::vector<AssemblyLink> ExtractAssemblyLinks(const p21::Model& model);

} // namespace smlib_step
