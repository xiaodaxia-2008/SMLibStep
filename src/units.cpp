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
    for (int64_t id : model.entity_order)
    {
        const Entity* ent = model.Find(id);
        if (!ent)
            continue;
        const auto* si = ent->FindRecord("SI_UNIT");
        const auto* conv = ent->FindRecord("CONVERSION_BASED_UNIT");
        if (si && si->params.size() >= 3 && si->params[2].IsEnum())
        {
            const std::string& name = si->params[2].text;
            const std::string prefix = si->params[1].IsEnum() ? si->params[1].text : "";
            if (name == "METRE" && !conv)
            {
                const double meters = SiPrefixScale(prefix);
                model.units.length_to_mm = meters * 1000.0;
                model.units.length_name = prefix.empty() ? "m"
                                                         : (prefix == "MILLI" ? "mm" : prefix + "_m");
            }
            else if (name == "RADIAN" && !conv)
            {
                model.units.angle_to_rad = 1.0;
                model.units.angle_name = "rad";
            }
        }
        if (conv && !conv->params.empty() && conv->params[0].IsStr())
        {
            const std::string uname = ToUpperAscii(conv->params[0].text);
            if (uname == "INCH")
            {
                model.units.length_to_mm = 25.4;
                model.units.length_name = "in";
            }
            else if (uname == "FOOT")
            {
                model.units.length_to_mm = 304.8;
                model.units.length_name = "ft";
            }
            else if (uname == "DEGREE")
            {
                model.units.angle_to_rad = kPi / 180.0;
                model.units.angle_name = "deg";
            }
        }
    }
}

} // namespace smlib_step::p21
