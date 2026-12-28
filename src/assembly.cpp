// SPDX-License-Identifier: Apache-2.0
#include "assembly.h"

#include <unordered_map>

namespace smlib_step
{

std::vector<AssemblyLink> ExtractAssemblyLinks(const p21::Model& model)
{
    std::unordered_map<int64_t, int64_t> pd_of_rep;
    for (int64_t id : model.entity_order)
    {
        const auto* ent = model.Find(id);
        if (!ent) continue;
        const auto* sdr = ent->FindRecord("SHAPE_DEFINITION_REPRESENTATION");
        if (!sdr || sdr->params.size() < 2) continue;

        int64_t pds_id = 0, rep_id = 0;
        if (!p21::GetRef(sdr->params, 0, pds_id) || !p21::GetRef(sdr->params, 1, rep_id))
            continue;
        const auto* pds_ent = model.Find(pds_id);
        if (!pds_ent) continue;
        const auto* pds = pds_ent->FindRecord("PRODUCT_DEFINITION_SHAPE");
        if (!pds || pds->params.size() < 3) continue;

        int64_t pd_id = 0;
        if (p21::GetRef(pds->params, 2, pd_id))
            pd_of_rep[rep_id] = pd_id;
    }

    struct ParentChildPd
    {
        int64_t parent_pd = 0;
        int64_t child_pd = 0;
    };
    std::unordered_map<int64_t, ParentChildPd> nauo_of_rel;
    for (int64_t id : model.entity_order)
    {
        const auto* ent = model.Find(id);
        if (!ent) continue;
        const auto* cdsr = ent->FindRecord("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION");
        if (!cdsr || cdsr->params.size() < 2) continue;

        int64_t rel_id = 0, pds_id = 0;
        if (!p21::GetRef(cdsr->params, 0, rel_id) || !p21::GetRef(cdsr->params, 1, pds_id))
            continue;
        const auto* pds_ent = model.Find(pds_id);
        if (!pds_ent) continue;
        const auto* pds = pds_ent->FindRecord("PRODUCT_DEFINITION_SHAPE");
        if (!pds || pds->params.size() < 3) continue;

        int64_t nauo_id = 0;
        if (!p21::GetRef(pds->params, 2, nauo_id)) continue;
        const auto* nauo_ent = model.Find(nauo_id);
        if (!nauo_ent) continue;
        const auto* nauo = nauo_ent->FindRecord("NEXT_ASSEMBLY_USAGE_OCCURRENCE");
        if (!nauo || nauo->params.size() < 5) continue;

        int64_t parent_pd = 0, child_pd = 0;
        if (p21::GetRef(nauo->params, 3, parent_pd) && p21::GetRef(nauo->params, 4, child_pd))
            nauo_of_rel[rel_id] = {parent_pd, child_pd};
    }

    std::vector<AssemblyLink> links;
    for (int64_t id : model.entity_order)
    {
        const auto* ent = model.Find(id);
        if (!ent) continue;
        const auto* rrwt = ent->FindRecord("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION");
        if (!rrwt) continue;

        const bool is_complex = (ent->records.size() > 1);
        const auto* rr = is_complex ? ent->FindRecord("REPRESENTATION_RELATIONSHIP") : rrwt;
        if (!rr || rr->params.size() < 4) continue;

        int64_t r1 = 0, r2 = 0;
        if (!p21::GetRef(rr->params, 2, r1) || !p21::GetRef(rr->params, 3, r2))
            continue;

        const p21::Value* xform = nullptr;
        if (is_complex && !rrwt->params.empty())
            xform = &rrwt->params[0];
        else if (!is_complex && rrwt->params.size() >= 5)
            xform = &rrwt->params[4];

        std::optional<int64_t> i1, i2;
        if (xform && xform->IsRef())
        {
            if (const auto* idt_ent = model.Find(xform->ref))
            {
                if (const auto* idt = idt_ent->FindRecord("ITEM_DEFINED_TRANSFORMATION"))
                {
                    int64_t a = 0, b = 0;
                    if (p21::GetRef(idt->params, 2, a) && p21::GetRef(idt->params, 3, b))
                    {
                        i1 = a;
                        i2 = b;
                    }
                }
            }
        }

        bool swapped = false;
        if (auto it = nauo_of_rel.find(id);
            it != nauo_of_rel.end() && it->second.parent_pd != it->second.child_pd)
        {
            auto p1 = pd_of_rep.find(r1);
            auto p2 = pd_of_rep.find(r2);
            if ((p1 != pd_of_rep.end() && p1->second == it->second.parent_pd) ||
                (p2 != pd_of_rep.end() && p2->second == it->second.child_pd))
            {
                swapped = true;
            }
        }

        if (swapped)
            links.push_back({r2, r1, i2, i1});
        else
            links.push_back({r1, r2, i1, i2});
    }
    return links;
}

} // namespace smlib_step
