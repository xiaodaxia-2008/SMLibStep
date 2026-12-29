// SPDX-License-Identifier: Apache-2.0
#include "step_p21_internal.h"

namespace smlib_step::p21
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

double SiPrefixScale(const std::string& prefix)
{
    if (prefix == "EXA")   return 1e18;
    if (prefix == "PETA")  return 1e15;
    if (prefix == "TERA")  return 1e12;
    if (prefix == "GIGA")  return 1e9;
    if (prefix == "MEGA")  return 1e6;
    if (prefix == "KILO")  return 1e3;
    if (prefix == "HECTO") return 1e2;
    if (prefix == "DECA")  return 1e1;
    if (prefix == "DECI")  return 1e-1;
    if (prefix == "CENTI") return 1e-2;
    if (prefix == "MILLI") return 1e-3;
    if (prefix == "MICRO") return 1e-6;
    if (prefix == "NANO")  return 1e-9;
    if (prefix == "PICO")  return 1e-12;
    return 1.0;
}

} // namespace

void ExtractUnits(Model& model)
{
    auto apply_unit_entity = [&](const Entity& ent, bool& has_len, bool& has_ang,
                                 bool& len_is_conv, bool& ang_is_conv) {
        const auto* si = ent.FindRecord("SI_UNIT");
        const auto* conv = ent.FindRecord("CONVERSION_BASED_UNIT");
        if (conv && !conv->params.empty() && conv->params[0].IsStr())
        {
            const std::string uname = ToUpperAscii(conv->params[0].text);
            if (uname == "INCH")
            {
                model.units.length_to_mm = 25.4;
                model.units.length_name = "in";
                has_len = true;
                len_is_conv = true;
            }
            else if (uname == "FOOT")
            {
                model.units.length_to_mm = 304.8;
                model.units.length_name = "ft";
                has_len = true;
                len_is_conv = true;
            }
            else if (uname == "DEGREE")
            {
                model.units.angle_to_rad = kPi / 180.0;
                model.units.angle_name = "deg";
                has_ang = true;
                ang_is_conv = true;
            }
        }
        if (si && si->params.size() >= 2 && !conv)
        {
            // Complex entity: SI_UNIT(prefix, name) -> 2 params
            // Simple entity:  SI_UNIT(dimensions, prefix, name) -> 3 params
            const size_t prefix_idx = (si->params.size() >= 3) ? 1 : 0;
            const size_t name_idx = prefix_idx + 1;
            if (si->params[name_idx].IsEnum())
            {
                const std::string& name = si->params[name_idx].text;
                const std::string prefix = si->params[prefix_idx].IsEnum() ? si->params[prefix_idx].text : "";
                if (name == "METRE" && !len_is_conv)
                {
                    const double meters = SiPrefixScale(prefix);
                    model.units.length_to_mm = meters * 1000.0;
                    model.units.length_name = prefix.empty() ? "m"
                                                             : (prefix == "MILLI" ? "mm" : prefix + "_m");
                    has_len = true;
                }
                else if (name == "RADIAN" && !ang_is_conv)
                {
                    model.units.angle_to_rad = 1.0;
                    model.units.angle_name = "rad";
                    has_ang = true;
                }
            }
        }
    };

    bool has_len = false, has_ang = false;
    bool len_is_conv = false, ang_is_conv = false;

    // 1. Prefer the active units explicitly assigned in GLOBAL_UNIT_ASSIGNED_CONTEXT
    for (int64_t id : model.entity_order)
    {
        const Entity* ent = model.Find(id);
        if (!ent)
            continue;
        const auto* guac = ent->FindRecord("GLOBAL_UNIT_ASSIGNED_CONTEXT");
        if (!guac)
            continue;
        const auto* unit_refs = GetList(guac->params, 0);
        if (!unit_refs)
            continue;
        for (const auto& uref : *unit_refs)
        {
            if (!uref.IsRef())
                continue;
            if (const Entity* uent = model.Find(uref.ref))
                apply_unit_entity(*uent, has_len, has_ang, len_is_conv, ang_is_conv);
        }
    }

    // 2. Fallback scan if GLOBAL_UNIT_ASSIGNED_CONTEXT didn't provide length or angle
    if (!has_len || !has_ang)
    {
        for (int64_t id : model.entity_order)
        {
            const Entity* ent = model.Find(id);
            if (!ent)
                continue;
            bool dummy_l = has_len, dummy_a = has_ang;
            apply_unit_entity(*ent, dummy_l, dummy_a, len_is_conv, ang_is_conv);
            has_len = dummy_l;
            has_ang = dummy_a;
        }
    }
}

} // namespace smlib_step::p21
