// SPDX-License-Identifier: Apache-2.0
#include "colors.h"

#include <algorithm>
#include <cctype>
#include <optional>
#include <string>

namespace smlib_step
{
namespace
{

std::string ToLowerCopy(std::string s)
{
    for (char& c : s)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

std::optional<ColorRGBA> PredefinedColor(const std::string& name)
{
    const std::string low = ToLowerCopy(name);
    if (low == "red")     return ColorRGBA{1.0f, 0.0f, 0.0f, 1.0f};
    if (low == "green")   return ColorRGBA{0.0f, 1.0f, 0.0f, 1.0f};
    if (low == "blue")    return ColorRGBA{0.0f, 0.0f, 1.0f, 1.0f};
    if (low == "yellow")  return ColorRGBA{1.0f, 1.0f, 0.0f, 1.0f};
    if (low == "magenta") return ColorRGBA{1.0f, 0.0f, 1.0f, 1.0f};
    if (low == "cyan")    return ColorRGBA{0.0f, 1.0f, 1.0f, 1.0f};
    if (low == "black")   return ColorRGBA{0.0f, 0.0f, 0.0f, 1.0f};
    if (low == "white")   return ColorRGBA{1.0f, 1.0f, 1.0f, 1.0f};
    return std::nullopt;
}

std::optional<ColorRGBA> ResolveColorEntity(const p21::Model& model, int64_t id, int depth = 0)
{
    if (depth > 12) return std::nullopt;
    const auto* ent = model.Find(id);
    if (!ent || ent->records.empty() || ent->records.size() > 1)
        return std::nullopt;
    const auto& rec = ent->records[0];

    if (rec.type == "COLOUR_RGB")
    {
        double r = 0.7, g = 0.7, b = 0.7;
        p21::GetDouble(rec.params, 1, r);
        p21::GetDouble(rec.params, 2, g);
        p21::GetDouble(rec.params, 3, b);
        return ColorRGBA{
            static_cast<float>(std::clamp(r, 0.0, 1.0)),
            static_cast<float>(std::clamp(g, 0.0, 1.0)),
            static_cast<float>(std::clamp(b, 0.0, 1.0)),
            1.0f};
    }

    if (rec.type == "DRAUGHTING_PRE_DEFINED_COLOUR")
    {
        if (const auto* s = p21::GetStr(rec.params, 0))
            return PredefinedColor(*s);
        return std::nullopt;
    }

    if (rec.type == "FILL_AREA_STYLE_COLOUR")
    {
        int64_t c_id = 0;
        if (p21::GetRef(rec.params, 1, c_id))
            return ResolveColorEntity(model, c_id, depth + 1);
    }

    if (rec.type == "FILL_AREA_STYLE")
    {
        if (const auto* list = p21::GetList(rec.params, 1))
        {
            for (const auto& v : *list)
            {
                if (v.IsRef())
                {
                    if (auto c = ResolveColorEntity(model, v.ref, depth + 1))
                        return c;
                }
            }
        }
    }

    if (rec.type == "SURFACE_STYLE_FILL_AREA")
    {
        int64_t f_id = 0;
        if (p21::GetRef(rec.params, 0, f_id))
            return ResolveColorEntity(model, f_id, depth + 1);
    }

    if (rec.type == "SURFACE_STYLE_RENDERING_WITH_PROPERTIES" ||
        rec.type == "SURFACE_STYLE_RENDERING")
    {
        std::optional<ColorRGBA> base;
        int64_t c_id = 0;
        if (p21::GetRef(rec.params, 1, c_id))
            base = ResolveColorEntity(model, c_id, depth + 1);
        if (base)
        {
            if (const auto* props = p21::GetList(rec.params, 2))
            {
                for (const auto& pv : *props)
                {
                    if (!pv.IsRef()) continue;
                    const auto* p_ent = model.Find(pv.ref);
                    if (!p_ent) continue;
                    if (const auto* tr_rec = p_ent->FindRecord("SURFACE_STYLE_TRANSPARENT"))
                    {
                        double tr = 0.0;
                        p21::GetDouble(tr_rec->params, 0, tr);
                        base->a = static_cast<float>(1.0 - std::clamp(tr, 0.0, 1.0));
                    }
                }
            }
        }
        return base;
    }

    if (rec.type == "SURFACE_SIDE_STYLE")
    {
        std::optional<ColorRGBA> result;
        if (const auto* styles = p21::GetList(rec.params, 1))
        {
            for (const auto& sv : *styles)
            {
                if (!sv.IsRef()) continue;
                if (auto c = ResolveColorEntity(model, sv.ref, depth + 1))
                {
                    if (!result)
                        result = c;
                    else if (c->a < 0.999f)
                        result->a = c->a;
                }
            }
        }
        return result;
    }

    if (rec.type == "SURFACE_STYLE_USAGE")
    {
        int64_t s_id = 0;
        if (p21::GetRef(rec.params, 1, s_id))
            return ResolveColorEntity(model, s_id, depth + 1);
    }

    if (rec.type == "PRESENTATION_STYLE_ASSIGNMENT" ||
        rec.type == "PRESENTATION_STYLE_BY_CONTEXT")
    {
        if (const auto* styles = p21::GetList(rec.params, 0))
        {
            for (const auto& sv : *styles)
            {
                if (!sv.IsRef()) continue;
                if (auto c = ResolveColorEntity(model, sv.ref, depth + 1))
                    return c;
            }
        }
    }

    return std::nullopt;
}

} // namespace

std::unordered_map<int64_t, ColorRGBA> ExtractStepColors(const p21::Model& model)
{
    std::unordered_map<int64_t, ColorRGBA> colors;
    for (int64_t id : model.entity_order)
    {
        const auto* ent = model.Find(id);
        if (!ent) continue;
        const auto* styled = ent->FindRecord("STYLED_ITEM");
        if (!styled || styled->params.size() < 3) continue;

        int64_t item_id = 0;
        if (!p21::GetRef(styled->params, 2, item_id))
            continue;

        const auto* style_list = p21::GetList(styled->params, 1);
        if (!style_list) continue;

        for (const auto& sv : *style_list)
        {
            if (!sv.IsRef()) continue;
            if (auto c = ResolveColorEntity(model, sv.ref))
            {
                colors[item_id] = *c;
                break;
            }
        }
    }
    return colors;
}

} // namespace smlib_step
