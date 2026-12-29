// SPDX-License-Identifier: Apache-2.0
#include <smlib_step/smlib_step.h>
#include "step_p21.h"

#include <SmApiGeneral.h>
#include <SmApiHeal.h>
#include <SmAxis2Placement.h>
#include <SmBSplineCurve.h>
#include <SmBSplineSurface.h>
#include <SmBrep.h>
#include <SmBrepData.h>
#include <SmCircle.h>
#include <SmCone.h>
#include <SmContext.h>
#include <SmCurve.h>
#include <SmCylinder.h>
#include <SmEdge.h>
#include <SmEllipse.h>
#include <SmFace.h>
#include <SmLine.h>
#include <SmOffsetSurface.h>
#include <SmPlane.h>
#include <SmRegion.h>
#include <SmSphere.h>
#include <SmSurfOfExtrusion.h>
#include <SmSurfOfRevolution.h>
#include <SmSurface.h>
#include <SmTArray.h>
#include <SmTorus.h>
#include <SmTrimmingTools.h>
#include <SmVertex.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <memory>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace smlib_step
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

std::string ToLowerAscii(std::string_view s)
{
    std::string out(s);
    for (char& ch : out)
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return out;
}

struct StepImporter
{
    const p21::Model& model;
    const ImportOptions& opts;
    SmContext& ctx;
    double length_scale = 1.0; // file unit -> target unit
    std::vector<std::string> warnings;
    std::unordered_map<int64_t, Color> entity_colors;
    std::unordered_map<int64_t, int64_t> shell_to_surface_model;
    std::unordered_map<int64_t, std::string> rep_to_product_name;
    std::unordered_map<int64_t, std::string> item_to_product_name;

    StepImporter(const p21::Model& m, const ImportOptions& o, SmContext& c)
        : model(m), opts(o), ctx(c)
    {
        const double target = (o.target_unit == LengthUnit::Metre) ? 1000.0 : 1.0;
        length_scale = m.units.length_to_mm / target;
        ParseColors();
        IndexSurfaceModels();
        IndexProductNames();
    }

    // ---- Colors & surface model associations ----

    bool ResolveStyleColor(const p21::Value& root_val, Color& out_color) const
    {
        std::vector<const p21::Value*> stack;
        stack.push_back(&root_val);
        std::unordered_set<int64_t> visited;

        while (!stack.empty())
        {
            const p21::Value* v = stack.back();
            stack.pop_back();
            if (!v)
                continue;

            if (v->IsList())
            {
                for (size_t i = v->list.size(); i > 0; --i)
                    stack.push_back(&v->list[i - 1]);
                continue;
            }
            if (!v->IsRef())
                continue;
            if (!visited.insert(v->ref).second)
                continue;

            const auto* ent = model.Find(v->ref);
            if (!ent)
                continue;

            if (const auto* rgb = ent->FindRecord("COLOUR_RGB"))
            {
                double r = 0.0, g = 0.0, b = 0.0;
                if (p21::GetDouble(rgb->params, 1, r) &&
                    p21::GetDouble(rgb->params, 2, g) &&
                    p21::GetDouble(rgb->params, 3, b))
                {
                    out_color.r = static_cast<float>(std::clamp(r, 0.0, 1.0));
                    out_color.g = static_cast<float>(std::clamp(g, 0.0, 1.0));
                    out_color.b = static_cast<float>(std::clamp(b, 0.0, 1.0));
                    out_color.a = 1.0f;
                    out_color.valid = true;
                    return true;
                }
            }

            if (const auto* pre = ent->FindRecord("DRAUGHTING_PRE_DEFINED_COLOUR"))
            {
                if (const std::string* name = p21::GetStr(pre->params, 0))
                {
                    const std::string low = ToLowerAscii(*name);
                    if (low == "red")          { out_color = {1.0f, 0.0f, 0.0f, 1.0f, true}; return true; }
                    if (low == "green")        { out_color = {0.0f, 1.0f, 0.0f, 1.0f, true}; return true; }
                    if (low == "blue")         { out_color = {0.0f, 0.0f, 1.0f, 1.0f, true}; return true; }
                    if (low == "yellow")       { out_color = {1.0f, 1.0f, 0.0f, 1.0f, true}; return true; }
                    if (low == "magenta")      { out_color = {1.0f, 0.0f, 1.0f, 1.0f, true}; return true; }
                    if (low == "cyan")         { out_color = {0.0f, 1.0f, 1.0f, 1.0f, true}; return true; }
                    if (low == "black")        { out_color = {0.0f, 0.0f, 0.0f, 1.0f, true}; return true; }
                    if (low == "white")        { out_color = {1.0f, 1.0f, 1.0f, 1.0f, true}; return true; }
                }
            }

            for (const auto& rec : ent->records)
            {
                for (size_t i = rec.params.size(); i > 0; --i)
                {
                    const auto& p = rec.params[i - 1];
                    if (p.IsRef() || p.IsList())
                        stack.push_back(&p);
                }
            }
        }
        return false;
    }

    void ParseColors()
    {
        // Pass 1: STYLED_ITEM
        for (int64_t id : model.entity_order)
        {
            const auto* ent = model.Find(id);
            if (!ent)
                continue;
            const auto* rec = ent->FindRecord("STYLED_ITEM");
            if (!rec || rec->params.size() < 3)
                continue;
            int64_t target_id = 0;
            if (!p21::GetRef(rec->params, 2, target_id))
                continue;
            Color col;
            if (ResolveStyleColor(rec->params[1], col))
                entity_colors[target_id] = col;
        }
        // Pass 2: OVER_RIDING_STYLED_ITEM overrides STYLED_ITEM
        for (int64_t id : model.entity_order)
        {
            const auto* ent = model.Find(id);
            if (!ent)
                continue;
            const auto* rec = ent->FindRecord("OVER_RIDING_STYLED_ITEM");
            if (!rec || rec->params.size() < 3)
                continue;
            int64_t target_id = 0;
            if (!p21::GetRef(rec->params, 2, target_id))
                continue;
            Color col;
            if (ResolveStyleColor(rec->params[1], col))
                entity_colors[target_id] = col;
        }
    }

    void IndexSurfaceModels()
    {
        for (int64_t id : model.entity_order)
        {
            const auto* ent = model.Find(id);
            if (!ent)
                continue;
            if (const auto* rec = ent->FindRecord("SHELL_BASED_SURFACE_MODEL"))
            {
                if (const auto* shells = p21::GetList(rec->params, 1))
                {
                    for (const auto& s : *shells)
                    {
                        if (s.IsRef())
                            shell_to_surface_model[s.ref] = id;
                    }
                }
            }
        }
    }

    static std::string TrimCopy(std::string_view s)
    {
        size_t a = 0;
        while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a])))
            ++a;
        size_t b = s.size();
        while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1])))
            --b;
        return std::string(s.substr(a, b - a));
    }

    std::string GetEntityName(int64_t entity_id) const
    {
        if (entity_id <= 0)
            return {};
        const auto* ent = model.Find(entity_id);
        if (!ent)
            return {};
        for (const auto& rec : ent->records)
        {
            if (const std::string* s = p21::GetStr(rec.params, 0))
            {
                std::string t = TrimCopy(*s);
                if (!t.empty())
                    return t;
            }
        }
        return {};
    }

    void IndexProductNames()
    {
        // 1. SHAPE_DEFINITION_REPRESENTATION -> PRODUCT_DEFINITION_SHAPE -> PRODUCT_DEFINITION -> FORMATION -> PRODUCT
        for (int64_t id : model.entity_order)
        {
            const auto* ent = model.Find(id);
            if (!ent)
                continue;
            const auto* sdr = ent->FindRecord("SHAPE_DEFINITION_REPRESENTATION");
            if (!sdr || sdr->params.size() < 2)
                continue;
            int64_t pds_id = 0, rep_id = 0;
            if (!p21::GetRef(sdr->params, 0, pds_id) || !p21::GetRef(sdr->params, 1, rep_id))
                continue;
            const auto* pds_ent = model.Find(pds_id);
            if (!pds_ent)
                continue;
            const auto* pds = pds_ent->FindRecord("PRODUCT_DEFINITION_SHAPE");
            if (!pds)
                continue;
            int64_t pd_id = 0;
            if (!p21::GetRef(pds->params, 2, pd_id))
                continue;
            const auto* pd_ent = model.Find(pd_id);
            if (!pd_ent)
                continue;
            const auto* pd = pd_ent->FindRecord("PRODUCT_DEFINITION");
            if (!pd)
                continue;
            int64_t pdf_id = 0;
            if (!p21::GetRef(pd->params, 2, pdf_id))
                continue;
            const auto* pdf_ent = model.Find(pdf_id);
            if (!pdf_ent)
                continue;
            const auto* pdf = pdf_ent->FindRecord("PRODUCT_DEFINITION_FORMATION");
            if (!pdf)
                pdf = pdf_ent->FindRecord("PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE");
            if (!pdf)
                continue;
            int64_t prod_id = 0;
            if (!p21::GetRef(pdf->params, 2, prod_id))
                continue;
            const auto* prod_ent = model.Find(prod_id);
            if (!prod_ent)
                continue;
            const auto* prod = prod_ent->FindRecord("PRODUCT");
            if (!prod)
                continue;
            std::string pname;
            if (const std::string* s1 = p21::GetStr(prod->params, 1))
                pname = TrimCopy(*s1);
            if (pname.empty())
            {
                if (const std::string* s0 = p21::GetStr(prod->params, 0))
                    pname = TrimCopy(*s0);
            }
            if (!pname.empty())
                rep_to_product_name[rep_id] = pname;
        }

        // 2. Propagate across representation relationships (e.g. SHAPE_REPRESENTATION_RELATIONSHIP)
        for (int iter = 0; iter < 4; ++iter)
        {
            bool grew = false;
            for (int64_t id : model.entity_order)
            {
                const auto* ent = model.Find(id);
                if (!ent)
                    continue;
                for (const auto& rec : ent->records)
                {
                    if (rec.type == "SHAPE_REPRESENTATION_RELATIONSHIP" ||
                        rec.type == "REPRESENTATION_RELATIONSHIP" ||
                        rec.type == "CONSTRUCTIVE_GEOMETRY_REPRESENTATION_RELATIONSHIP")
                    {
                        int64_t r1 = 0, r2 = 0;
                        if (p21::GetRef(rec.params, 2, r1) && p21::GetRef(rec.params, 3, r2))
                        {
                            const auto it1 = rep_to_product_name.find(r1);
                            const auto it2 = rep_to_product_name.find(r2);
                            if (it1 == rep_to_product_name.end() && it2 != rep_to_product_name.end())
                            {
                                rep_to_product_name[r1] = it2->second;
                                grew = true;
                            }
                            else if (it2 == rep_to_product_name.end() && it1 != rep_to_product_name.end())
                            {
                                rep_to_product_name[r2] = it1->second;
                                grew = true;
                            }
                        }
                    }
                }
            }
            if (!grew)
                break;
        }

        // 3. Map every representation's items -> owning product name
        for (int64_t id : model.entity_order)
        {
            const auto* ent = model.Find(id);
            if (!ent)
                continue;
            for (const auto& rec : ent->records)
            {
                const std::string& t = rec.type;
                if (t.size() < 14 || t.compare(t.size() - 14, 14, "REPRESENTATION") != 0)
                    continue;
                const auto* items = p21::GetList(rec.params, 1);
                if (!items)
                    continue;
                std::string pname;
                const auto it = rep_to_product_name.find(id);
                if (it != rep_to_product_name.end())
                    pname = it->second;
                else if (const std::string* s0 = p21::GetStr(rec.params, 0))
                    pname = TrimCopy(*s0);
                if (pname.empty())
                    continue;
                for (const auto& item : *items)
                {
                    if (item.IsRef())
                        item_to_product_name.emplace(item.ref, pname);
                }
            }
        }
    }

    std::string LookupProductName(int64_t entity_id) const
    {
        if (entity_id <= 0)
            return {};
        const auto it = item_to_product_name.find(entity_id);
        return (it != item_to_product_name.end()) ? it->second : std::string{};
    }

    Color LookupColor(int64_t entity_id) const
    {
        const auto it = entity_colors.find(entity_id);
        return (it != entity_colors.end()) ? it->second : Color{};
    }

    // ---- Low-level geometry helpers ----

    bool ReadPoint(int64_t id, SmPoint3d& out) const
    {
        const auto* ent = model.Find(id);
        if (!ent)
            return false;
        const auto* rec = ent->FindRecord("CARTESIAN_POINT");
        if (!rec || rec->params.size() < 2)
            return false;
        const auto* coords = p21::GetList(rec->params, 1);
        if (!coords || coords->size() < 3)
            return false;
        double x = 0.0, y = 0.0, z = 0.0;
        if (!p21::GetDouble(*coords, 0, x) || !p21::GetDouble(*coords, 1, y) ||
            !p21::GetDouble(*coords, 2, z))
            return false;
        out.Set(x * length_scale, y * length_scale, z * length_scale);
        return true;
    }

    bool ReadVertexPoint(int64_t vp_id, SmPoint3d& out) const
    {
        const auto* ent = model.Find(vp_id);
        if (!ent)
            return false;
        const auto* rec = ent->FindRecord("VERTEX_POINT");
        if (!rec)
            return false;
        int64_t pt_id = 0;
        if (!p21::GetRef(rec->params, 1, pt_id))
            return false;
        return ReadPoint(pt_id, out);
    }

    bool ReadDirection(int64_t id, SmVector3d& out) const
    {
        const auto* ent = model.Find(id);
        if (!ent)
            return false;
        const auto* rec = ent->FindRecord("DIRECTION");
        if (!rec || rec->params.size() < 2)
            return false;
        const auto* comps = p21::GetList(rec->params, 1);
        if (!comps || comps->size() < 3)
            return false;
        double x = 0.0, y = 0.0, z = 0.0;
        if (!p21::GetDouble(*comps, 0, x) || !p21::GetDouble(*comps, 1, y) ||
            !p21::GetDouble(*comps, 2, z))
            return false;
        out.Set(x, y, z);
        if (out.Length() > 0.0)
            out.Unitize();
        return true;
    }

    bool ReadVector(int64_t id, SmVector3d& dir_out, double& mag_out) const
    {
        const auto* ent = model.Find(id);
        if (!ent)
            return false;
        const auto* rec = ent->FindRecord("VECTOR");
        if (!rec || rec->params.size() < 3)
            return false;
        int64_t dir_id = 0;
        double mag = 1.0;
        if (!p21::GetRef(rec->params, 1, dir_id) || !p21::GetDouble(rec->params, 2, mag))
            return false;
        if (!ReadDirection(dir_id, dir_out))
            return false;
        mag_out = mag * length_scale;
        return true;
    }

    static void OrthonormalBasis(const SmVector3d& z_in, const SmVector3d* opt_x,
                                 SmVector3d& x_out, SmVector3d& y_out, SmVector3d& z_out)
    {
        z_out = z_in;
        if (z_out.Length() < 1e-12)
            z_out.Set(0.0, 0.0, 1.0);
        else
            z_out.Unitize();

        if (opt_x && opt_x->Length() > 1e-12)
        {
            const double dot = opt_x->Dot(z_out);
            x_out.Set(opt_x->x - dot * z_out.x,
                      opt_x->y - dot * z_out.y,
                      opt_x->z - dot * z_out.z);
        }
        if (!opt_x || x_out.Length() < 1e-12)
        {
            SmVector3d ref = (std::fabs(z_out.x) < 0.9) ? SmVector3d(1.0, 0.0, 0.0)
                                                        : SmVector3d(0.0, 1.0, 0.0);
            x_out = ref * z_out;
        }
        x_out.Unitize();
        y_out = z_out * x_out;
        y_out.Unitize();
    }

    bool ReadAxis2Placement3d(int64_t id, SmAxis2Placement& out) const
    {
        const auto* ent = model.Find(id);
        if (!ent)
            return false;
        const auto* rec = ent->FindRecord("AXIS2_PLACEMENT_3D");
        if (!rec || rec->params.size() < 2)
            return false;
        int64_t pt_id = 0;
        if (!p21::GetRef(rec->params, 1, pt_id))
            return false;
        SmPoint3d origin;
        if (!ReadPoint(pt_id, origin))
            return false;

        SmVector3d z_axis(0.0, 0.0, 1.0);
        int64_t axis_id = 0;
        if (p21::GetRef(rec->params, 2, axis_id))
            ReadDirection(axis_id, z_axis);

        SmVector3d x_raw;
        const SmVector3d* opt_x = nullptr;
        int64_t ref_id = 0;
        if (p21::GetRef(rec->params, 3, ref_id) && ReadDirection(ref_id, x_raw))
            opt_x = &x_raw;

        SmVector3d x_axis, y_axis, z_axis_u;
        OrthonormalBasis(z_axis, opt_x, x_axis, y_axis, z_axis_u);
        out.SetCanonical(origin, x_axis, y_axis);
        return true;
    }

    // ---- Curves ----

    int64_t UnwrapCurveId(int64_t c_id) const
    {
        for (int depth = 0; depth < 8; ++depth)
        {
            const auto* ent = model.Find(c_id);
            if (!ent)
                return c_id;
            const auto* rec = ent->FindRecord("SURFACE_CURVE");
            if (!rec)
                rec = ent->FindRecord("SEAM_CURVE");
            if (!rec)
                rec = ent->FindRecord("INTERSECTION_CURVE");
            if (!rec)
                return c_id;
            int64_t inner = 0;
            if (!p21::GetRef(rec->params, 1, inner))
                return c_id;
            c_id = inner;
        }
        return c_id;
    }

    // Ported 1:1 from solidcraft (solidcore/crates/solidcore-step/src/topology.rs::project):
    // Find the parameter in [a, b] of the curve's point nearest p by sampling each knot span,
    // refining the best sample and every sampled local minimum with golden-section search,
    // and preferring exact domain endpoints when they tie within tolerance.
    static double ProjectPointOntoBSpline(SmBSplineCurve& c,
                                          double a,
                                          double b,
                                          const std::vector<double>& interior_knots,
                                          const SmPoint3d& p,
                                          bool closed)
    {
        constexpr size_t kMaxSamples = 4096;
        std::vector<double> breaks;
        breaks.reserve(interior_knots.size());
        for (double k : interior_knots)
        {
            if (k > a && k < b && (breaks.empty() || k > breaks.back()))
                breaks.push_back(k);
        }
        const size_t spans = breaks.size() + 1;
        const size_t per = std::clamp<size_t>(kMaxSamples / spans, 1, 8);
        std::vector<double> ts;
        ts.reserve(spans * per + 1);
        double lo = a;
        for (double hi : breaks)
        {
            for (size_t k = 0; k < per; ++k)
                ts.push_back(lo + (hi - lo) * static_cast<double>(k) / static_cast<double>(per));
            lo = hi;
        }
        for (size_t k = 0; k < per; ++k)
            ts.push_back(lo + (b - lo) * static_cast<double>(k) / static_cast<double>(per));
        ts.push_back(b);

        if (ts.size() > kMaxSamples)
        {
            const size_t stride = (ts.size() + kMaxSamples - 1) / kMaxSamples;
            const double last_val = ts.back();
            std::vector<double> sub;
            sub.reserve((ts.size() + stride - 1) / stride + 1);
            for (size_t i = 0; i < ts.size(); i += stride)
                sub.push_back(ts[i]);
            sub.push_back(last_val);
            ts.swap(sub);
        }

        auto dist = [&](double t) -> double {
            SmVector3d pt[1];
            if (c.Evaluate(t, 0, TRUE, pt, FALSE) != SM_SUCCESS)
                return std::numeric_limits<double>::infinity();
            const double dx = pt[0].x - p.x;
            const double dy = pt[0].y - p.y;
            const double dz = pt[0].z - p.z;
            return std::sqrt(dx * dx + dy * dy + dz * dz);
        };

        std::vector<double> d(ts.size());
        size_t best = 0;
        for (size_t i = 0; i < ts.size(); ++i)
        {
            d[i] = dist(ts[i]);
            if (d[i] < d[best])
                best = i;
        }

        const size_t last = ts.size() - 1;
        const double g = 0.5 * (std::sqrt(5.0) - 1.0);
        auto refined = [&](size_t i) -> double {
            double x0 = ts[(i > 0) ? (i - 1) : 0];
            double x1 = ts[std::min(i + 1, last)];
            double c1 = x1 - g * (x1 - x0);
            double c2 = x0 + g * (x1 - x0);
            double f1 = dist(c1);
            double f2 = dist(c2);
            for (int iter = 0; iter < 200; ++iter)
            {
                if (x1 - x0 <= 1e-15 * (1.0 + std::max(std::fabs(x0), std::fabs(x1))))
                    break;
                if (f1 < f2)
                {
                    x1 = c2;
                    c2 = c1;
                    f2 = f1;
                    c1 = x1 - g * (x1 - x0);
                    f1 = dist(c1);
                }
                else
                {
                    x0 = c1;
                    c1 = c2;
                    f1 = f2;
                    c2 = x0 + g * (x1 - x0);
                    f2 = dist(c2);
                }
            }
            return 0.5 * (x0 + x1);
        };

        double t_best = refined(best);
        double d_best = dist(t_best);

        auto consider = [&](double cand) {
            const double dc = dist(cand);
            if (dc < d_best)
            {
                t_best = cand;
                d_best = dc;
            }
        };

        if (closed && (best == 0 || best == last))
            consider(refined((best == 0) ? last : 0));

        consider(a);
        consider(b);
        consider(ts[best]);

        for (size_t i = 0; i < ts.size(); ++i)
        {
            if (i == best)
                continue;
            const double left = (i > 0) ? d[i - 1] : std::numeric_limits<double>::infinity();
            const double right = (i + 1 < ts.size()) ? d[i + 1] : std::numeric_limits<double>::infinity();
            if (d[i] < left && d[i] <= right)
                consider(refined(i));
        }

        const double p_len = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        const double tie = 1e-12 * (1.0 + p_len);
        if (std::fabs(dist(a) - d_best) <= tie)
            return a;
        if (std::fabs(dist(b) - d_best) <= tie)
            return b;
        return std::clamp(t_best, a, b);
    }

    SmBSplineCurve* BuildBSplineCurve(const p21::Entity& ent, std::vector<double>* out_knots = nullptr)
    {
        const auto* bsc = ent.FindRecord("B_SPLINE_CURVE");
        const auto* knots_rec = ent.FindRecord("B_SPLINE_CURVE_WITH_KNOTS");
        if (!bsc && !knots_rec)
            return nullptr;

        int64_t degree = 0;
        const std::vector<p21::Value>* cp_list = nullptr;
        const std::vector<p21::Value>* mult_list = nullptr;
        const std::vector<p21::Value>* knot_list = nullptr;

        if (bsc)
        {
            p21::GetInt(bsc->params, 0, degree);
            cp_list = p21::GetList(bsc->params, 1);
            if (knots_rec)
            {
                mult_list = p21::GetList(knots_rec->params, 0);
                knot_list = p21::GetList(knots_rec->params, 1);
            }
        }
        else if (knots_rec)
        {
            p21::GetInt(knots_rec->params, 1, degree);
            cp_list = p21::GetList(knots_rec->params, 2);
            mult_list = p21::GetList(knots_rec->params, 6);
            knot_list = p21::GetList(knots_rec->params, 7);
        }

        if (!cp_list || cp_list->empty() || degree < 1)
            return nullptr;

        SmTArray<SmPoint3d> cps;
        cps.SetSize(static_cast<ULONG>(cp_list->size()));
        for (size_t i = 0; i < cp_list->size(); ++i)
        {
            SmPoint3d p;
            if (!(*cp_list)[i].IsRef() || !ReadPoint((*cp_list)[i].ref, p))
                return nullptr;
            cps[static_cast<ULONG>(i)] = p;
        }

        SmTArray<ULONG> mults;
        SmTArray<double> knots;
        if (mult_list && knot_list && mult_list->size() == knot_list->size() && !mult_list->empty())
        {
            mults.SetSize(static_cast<ULONG>(mult_list->size()));
            knots.SetSize(static_cast<ULONG>(knot_list->size()));
            for (size_t i = 0; i < mult_list->size(); ++i)
            {
                int64_t m = 1;
                double k = 0.0;
                p21::GetInt(*mult_list, i, m);
                p21::GetDouble(*knot_list, i, k);
                mults[static_cast<ULONG>(i)] = static_cast<ULONG>(m);
                knots[static_cast<ULONG>(i)] = k;
            }
        }
        else
        {
            const ULONG n = cps.GetSize();
            const ULONG d = static_cast<ULONG>(degree);
            if (n <= d)
                return nullptr;
            const ULONG n_int = n - d - 1;
            mults.SetSize(n_int + 2);
            knots.SetSize(n_int + 2);
            mults[0] = d + 1;
            knots[0] = 0.0;
            for (ULONG i = 0; i < n_int; ++i)
            {
                mults[i + 1] = 1;
                knots[i + 1] = static_cast<double>(i + 1) / static_cast<double>(n_int + 1);
            }
            mults[n_int + 1] = d + 1;
            knots[n_int + 1] = 1.0;
        }

        SmTArray<double> weights;
        const SmTArray<double>* p_weights = nullptr;
        if (const auto* rat = ent.FindRecord("RATIONAL_B_SPLINE_CURVE"))
        {
            if (const auto* wlist = p21::GetList(rat->params, 0))
            {
                if (wlist->size() == cp_list->size())
                {
                    weights.SetSize(static_cast<ULONG>(wlist->size()));
                    for (size_t i = 0; i < wlist->size(); ++i)
                    {
                        double w = 1.0;
                        p21::GetDouble(*wlist, i, w);
                        weights[static_cast<ULONG>(i)] = w;
                    }
                    p_weights = &weights;
                }
            }
        }

        if (out_knots)
        {
            out_knots->clear();
            out_knots->reserve(knots.GetSize());
            for (ULONG i = 0; i < knots.GetSize(); ++i)
                out_knots->push_back(knots[i]);
        }

        // Unclamped / periodic B-spline curves are supported natively by SmBSplineCurve::CreateCanonical.

        SmBSplineCurve* crv = nullptr;
        const SmStatus st = SmBSplineCurve::CreateCanonical(
            ctx,
            3,
            static_cast<ULONG>(degree),
            cps,
            SM_CF_UNSPECIFIED,
            mults,
            knots,
            SM_KT_UNSPECIFIED,
            p_weights,
            nullptr,
            crv);
        return (st == SM_SUCCESS) ? crv : nullptr;
    }

    SmCurve* BuildCurve(int64_t id)
    {
        id = UnwrapCurveId(id);
        const auto* ent = model.Find(id);
        if (!ent)
            return nullptr;

        if (const auto* rec = ent->FindRecord("LINE"))
        {
            int64_t pt_id = 0, vec_id = 0;
            if (!p21::GetRef(rec->params, 1, pt_id) || !p21::GetRef(rec->params, 2, vec_id))
                return nullptr;
            SmPoint3d pt;
            SmVector3d dir;
            double mag = 1.0;
            if (!ReadPoint(pt_id, pt) || !ReadVector(vec_id, dir, mag))
                return nullptr;
            SmLine* line = nullptr;
            const SmStatus st = SmLine::CreateCanonical(ctx, pt, dir, line);
            return (st == SM_SUCCESS) ? line : nullptr;
        }

        if (const auto* rec = ent->FindRecord("CIRCLE"))
        {
            int64_t pl_id = 0;
            double radius = 0.0;
            if (!p21::GetRef(rec->params, 1, pl_id) || !p21::GetDouble(rec->params, 2, radius))
                return nullptr;
            SmAxis2Placement pl;
            if (!ReadAxis2Placement3d(pl_id, pl))
                return nullptr;
            SmCircle* circle = nullptr;
            const SmStatus st = SmCircle::CreateCanonical(
                ctx, pl, radius * length_scale, circle, nullptr, nullptr);
            return (st == SM_SUCCESS) ? circle : nullptr;
        }

        if (const auto* rec = ent->FindRecord("ELLIPSE"))
        {
            int64_t pl_id = 0;
            double r1 = 0.0, r2 = 0.0;
            if (!p21::GetRef(rec->params, 1, pl_id) || !p21::GetDouble(rec->params, 2, r1) ||
                !p21::GetDouble(rec->params, 3, r2))
                return nullptr;
            SmAxis2Placement pl;
            if (!ReadAxis2Placement3d(pl_id, pl))
                return nullptr;
            SmEllipse* ell = nullptr;
            const SmStatus st = SmEllipse::CreateCanonical(
                ctx, pl, r1 * length_scale, r2 * length_scale, ell, nullptr, nullptr);
            return (st == SM_SUCCESS) ? ell : nullptr;
        }

        if (ent->HasRecord("B_SPLINE_CURVE_WITH_KNOTS") || ent->HasRecord("B_SPLINE_CURVE"))
        {
            return BuildBSplineCurve(*ent);
        }

        return nullptr;
    }

    // Build an exact 3D edge curve running from p0 (v_start) to p1 (v_end),
    // matching the edge's own direction (same_sense already folded into the curve).
    SmCurve* BuildEdgeCurve(int64_t c_id, const SmPoint3d& p0, const SmPoint3d& p1,
                            bool closed, bool same_sense)
    {
        c_id = UnwrapCurveId(c_id);
        const auto* ent = model.Find(c_id);
        if (!ent)
            return nullptr;

        if (ent->FindRecord("LINE"))
        {
            if ((p1 - p0).Length() < 1e-12)
                return nullptr;
            SmLine* line = nullptr;
            const SmStatus st = SmLine::CreateLineSegment(ctx, 3, p0, p1, line, nullptr);
            return (st == SM_SUCCESS) ? line : nullptr;
        }

        if (const auto* rec = ent->FindRecord("CIRCLE"))
        {
            int64_t pl_id = 0;
            double radius = 0.0;
            if (!p21::GetRef(rec->params, 1, pl_id) || !p21::GetDouble(rec->params, 2, radius))
                return nullptr;
            SmAxis2Placement pl;
            if (!ReadAxis2Placement3d(pl_id, pl))
                return nullptr;

            const double r = radius * length_scale;
            const SmPoint3d center = pl.GetOrigin();
            SmVector3d z = pl.GetZAxis();
            if (!same_sense)
                z = -z;

            SmVector3d x_dir = p0 - center;
            x_dir = x_dir - z * x_dir.Dot(z);
            if (x_dir.Length() < 1e-12)
                x_dir = pl.GetXAxis();
            x_dir.Unitize();
            SmVector3d y_dir = z * x_dir;
            y_dir.Unitize();

            double sweep = 360.0;
            if (!closed)
            {
                const SmVector3d d1 = p1 - center;
                double deg = std::atan2(d1.Dot(y_dir), d1.Dot(x_dir)) * kRadToDeg;
                deg = std::fmod(deg + 360.0, 360.0);
                if (deg < 1e-9)
                    deg = 360.0;
                sweep = deg;
            }

            SmAxis2Placement a;
            if (a.SetSTEPCanonical(center, z, x_dir) != SM_SUCCESS)
                a.SetCanonical(center, x_dir, y_dir);

            SmExtent1d ivl(0.0, sweep);
            SmCircle* circle = nullptr;
            const SmStatus st = SmCircle::CreateCanonical(
                ctx, a, r, circle, (sweep < 360.0 - 1e-9) ? &ivl : nullptr, nullptr);
            return (st == SM_SUCCESS) ? circle : nullptr;
        }

        if (const auto* rec = ent->FindRecord("ELLIPSE"))
        {
            int64_t pl_id = 0;
            double r1 = 0.0, r2 = 0.0;
            if (!p21::GetRef(rec->params, 1, pl_id) || !p21::GetDouble(rec->params, 2, r1) ||
                !p21::GetDouble(rec->params, 3, r2))
                return nullptr;
            SmAxis2Placement pl;
            if (!ReadAxis2Placement3d(pl_id, pl))
                return nullptr;

            const double rx = r1 * length_scale;
            const double ry = r2 * length_scale;
            const SmPoint3d center = pl.GetOrigin();
            const SmVector3d x = pl.GetXAxis();
            const SmVector3d y = pl.GetYAxis();

            auto angle_deg = [&](const SmPoint3d& pt) -> double {
                const SmVector3d d = pt - center;
                double deg = std::atan2(d.Dot(y) / ry, d.Dot(x) / rx) * kRadToDeg;
                return std::fmod(deg + 360.0, 360.0);
            };

            const double a0 = angle_deg(p0);
            const double a1 = angle_deg(p1);
            double start = same_sense ? a0 : a1;
            double span = closed ? 360.0
                                 : std::fmod((same_sense ? (a1 - a0) : (a0 - a1)) + 720.0, 360.0);
            if (span < 1e-9)
                span = 360.0;
            if (start + span > 360.0)
                start -= 360.0;

            SmExtent1d ivl(start, start + span);
            SmEllipse* ell = nullptr;
            if (SmEllipse::CreateCanonical(ctx, pl, rx, ry, ell, &ivl, nullptr) != SM_SUCCESS || !ell)
                return nullptr;
            if (!same_sense)
            {
                SmExtent1d rev;
                ell->ReverseParameterization(ell->GetNaturalInterval(), rev);
            }
            return ell;
        }

        if (ent->HasRecord("B_SPLINE_CURVE_WITH_KNOTS") || ent->HasRecord("B_SPLINE_CURVE"))
        {
            std::vector<double> curve_knots;
            std::unique_ptr<SmBSplineCurve> c(BuildBSplineCurve(*ent, &curve_knots));
            if (!c)
                return nullptr;

            const SmExtent1d nat = c->GetNaturalInterval();
            const double lo = nat.GetMin();
            const double hi = nat.GetMax();
            double t0 = lo, t1 = hi;

            if (!closed)
            {
                SmVector3d a[1], b[1];
                const bool have_ends = (c->Evaluate(lo, 0, TRUE, a, FALSE) == SM_SUCCESS &&
                                        c->Evaluate(hi, 0, FALSE, b, FALSE) == SM_SUCCESS);
                const bool curve_closed = have_ends &&
                    ((a[0] - b[0]).Length() <= 1e-6 * std::max(1.0, a[0].Length()));

                t0 = ProjectPointOntoBSpline(*c, lo, hi, curve_knots, p0, curve_closed);
                t1 = ProjectPointOntoBSpline(*c, lo, hi, curve_knots, p1, curve_closed);

                if (curve_closed)
                {
                    const double span = hi - lo;
                    const double eps = 1e-9 * std::max(1.0, span);
                    {
                        if (same_sense)
                        {
                            if (t0 >= hi - eps) t0 = lo;
                            if (t1 <= lo + eps) t1 = hi;
                        }
                        else
                        {
                            if (t0 <= lo + eps) t0 = hi;
                            if (t1 >= hi - eps) t1 = lo;
                        }
                        const double from = same_sense ? t0 : t1;
                        const double to = same_sense ? t1 : t0;
                        if (from > to + eps)
                        {
                            std::unique_ptr<SmBSplineCurve> tail(std::move(c));
                            std::unique_ptr<SmBSplineCurve> head(BuildBSplineCurve(*ent));
                            if (head)
                            {
                                SmExtent1d ivl_tail(from, hi), ivl_head(lo, to);
                                if (tail->Trim(ivl_tail) == SM_SUCCESS &&
                                    head->Trim(ivl_head) == SM_SUCCESS)
                                {
                                    SmTArray<SmBSplineCurve*> parts;
                                    parts.Add(tail.get());
                                    parts.Add(head.get());
                                    SmBSplineCurve* joined = nullptr;
                                    if (SmBSplineCurve::CreateByJoining(ctx, parts, nullptr, joined) == SM_SUCCESS &&
                                        joined)
                                    {
                                        std::unique_ptr<SmBSplineCurve> res(joined);
                                        if (!same_sense)
                                        {
                                            SmExtent1d rev;
                                            res->ReverseParameterization(res->GetNaturalInterval(), rev);
                                        }
                                        return res.release();
                                    }
                                }
                            }
                            return nullptr;
                        }
                    }
                }
            }
            else if (!same_sense)
            {
                std::swap(t0, t1);
            }

            const double from = std::min(t0, t1);
            const double to = std::max(t0, t1);
            if (to - from > 1e-12 && (from > lo + 1e-12 || to < hi - 1e-12))
            {
                SmExtent1d ivl(from, to);
                c->Trim(ivl);
            }
            if (t0 > t1)
            {
                SmExtent1d rev;
                c->ReverseParameterization(c->GetNaturalInterval(), rev);
            }
            return c.release();
        }

        return nullptr;
    }

    // ---- Surfaces ----

    SmSurface* BuildBSplineSurface(const p21::Entity& ent)
    {
        const auto* bss = ent.FindRecord("B_SPLINE_SURFACE");
        const auto* knots_rec = ent.FindRecord("B_SPLINE_SURFACE_WITH_KNOTS");
        if (!bss && !knots_rec)
            return nullptr;

        int64_t u_deg = 0, v_deg = 0;
        const std::vector<p21::Value>* cp_grid = nullptr;
        const std::vector<p21::Value>* u_mult_list = nullptr;
        const std::vector<p21::Value>* v_mult_list = nullptr;
        const std::vector<p21::Value>* u_knot_list = nullptr;
        const std::vector<p21::Value>* v_knot_list = nullptr;

        if (bss)
        {
            p21::GetInt(bss->params, 0, u_deg);
            p21::GetInt(bss->params, 1, v_deg);
            cp_grid = p21::GetList(bss->params, 2);
            if (knots_rec)
            {
                u_mult_list = p21::GetList(knots_rec->params, 0);
                v_mult_list = p21::GetList(knots_rec->params, 1);
                u_knot_list = p21::GetList(knots_rec->params, 2);
                v_knot_list = p21::GetList(knots_rec->params, 3);
            }
        }
        else if (knots_rec)
        {
            p21::GetInt(knots_rec->params, 1, u_deg);
            p21::GetInt(knots_rec->params, 2, v_deg);
            cp_grid = p21::GetList(knots_rec->params, 3);
            u_mult_list = p21::GetList(knots_rec->params, 8);
            v_mult_list = p21::GetList(knots_rec->params, 9);
            u_knot_list = p21::GetList(knots_rec->params, 10);
            v_knot_list = p21::GetList(knots_rec->params, 11);
        }

        if (!cp_grid || cp_grid->empty() || u_deg < 1 || v_deg < 1)
            return nullptr;

        const size_t n_u = cp_grid->size();
        if (!(*cp_grid)[0].IsList() || (*cp_grid)[0].list.empty())
            return nullptr;
        const size_t n_v = (*cp_grid)[0].list.size();

        // SmBSplineSurface::CreateCanonical expects u-major flattened array (i*n_v + j)
        SmTArray<SmPoint3d> cps;
        cps.SetSize(static_cast<ULONG>(n_u * n_v));
        for (size_t i = 0; i < n_u; ++i)
        {
            if (!(*cp_grid)[i].IsList() || (*cp_grid)[i].list.size() != n_v)
                return nullptr;
            for (size_t j = 0; j < n_v; ++j)
            {
                SmPoint3d p;
                if (!(*cp_grid)[i].list[j].IsRef() || !ReadPoint((*cp_grid)[i].list[j].ref, p))
                    return nullptr;
                cps[static_cast<ULONG>(i * n_v + j)] = p;
            }
        }

        auto make_knots = [](const std::vector<p21::Value>* ml,
                             const std::vector<p21::Value>* kl,
                             size_t n_ctrl, int64_t deg,
                             SmTArray<ULONG>& mults, SmTArray<double>& knots) -> bool {
            if (ml && kl && ml->size() == kl->size() && !ml->empty())
            {
                mults.SetSize(static_cast<ULONG>(ml->size()));
                knots.SetSize(static_cast<ULONG>(kl->size()));
                for (size_t i = 0; i < ml->size(); ++i)
                {
                    int64_t m = 1;
                    double k = 0.0;
                    p21::GetInt(*ml, i, m);
                    p21::GetDouble(*kl, i, k);
                    mults[static_cast<ULONG>(i)] = static_cast<ULONG>(m);
                    knots[static_cast<ULONG>(i)] = k;
                }
                return true;
            }
            if (n_ctrl <= static_cast<size_t>(deg))
                return false;
            const size_t n_int = n_ctrl - static_cast<size_t>(deg) - 1;
            mults.SetSize(static_cast<ULONG>(n_int + 2));
            knots.SetSize(static_cast<ULONG>(n_int + 2));
            mults[0] = static_cast<ULONG>(deg + 1);
            knots[0] = 0.0;
            for (size_t i = 0; i < n_int; ++i)
            {
                mults[static_cast<ULONG>(i + 1)] = 1;
                knots[static_cast<ULONG>(i + 1)] =
                    static_cast<double>(i + 1) / static_cast<double>(n_int + 1);
            }
            mults[static_cast<ULONG>(n_int + 1)] = static_cast<ULONG>(deg + 1);
            knots[static_cast<ULONG>(n_int + 1)] = 1.0;
            return true;
        };

        SmTArray<ULONG> u_mults, v_mults;
        SmTArray<double> u_knots, v_knots;
        if (!make_knots(u_mult_list, u_knot_list, n_u, u_deg, u_mults, u_knots) ||
            !make_knots(v_mult_list, v_knot_list, n_v, v_deg, v_mults, v_knots))
            return nullptr;

        SmTArray<double> weights;
        const SmTArray<double>* p_weights = nullptr;
        if (const auto* rat = ent.FindRecord("RATIONAL_B_SPLINE_SURFACE"))
        {
            if (const auto* wgrid = p21::GetList(rat->params, 0))
            {
                if (wgrid->size() == n_u)
                {
                    weights.SetSize(static_cast<ULONG>(n_u * n_v));
                    bool ok = true;
                    for (size_t i = 0; i < n_u && ok; ++i)
                    {
                        if (!(*wgrid)[i].IsList() || (*wgrid)[i].list.size() != n_v)
                        {
                            ok = false;
                            break;
                        }
                        for (size_t j = 0; j < n_v; ++j)
                        {
                            double w = 1.0;
                            p21::GetDouble((*wgrid)[i].list, j, w);
                            weights[static_cast<ULONG>(i * n_v + j)] = w;
                        }
                    }
                    if (ok)
                        p_weights = &weights;
                }
            }
        }

        // Unclamped / periodic B-spline surfaces are supported natively by SmBSplineSurface::CreateCanonical.

        SmBSplineSurface* srf = nullptr;
        const SmStatus st = SmBSplineSurface::CreateCanonical(
            ctx,
            static_cast<ULONG>(u_deg),
            static_cast<ULONG>(v_deg),
            cps,
            SM_SF_UNSPECIFIED,
            u_mults,
            v_mults,
            u_knots,
            v_knots,
            SM_KT_UNSPECIFIED,
            p_weights,
            nullptr,
            srf);
        return (st == SM_SUCCESS) ? srf : nullptr;
    }

    static double LargestGapAngle(std::vector<double> angs)
    {
        if (angs.empty())
            return 0.0;
        std::sort(angs.begin(), angs.end());
        if (angs.size() == 1)
            return angs[0] + kPi;
        double best_gap = -1.0;
        double best_start = angs[0];
        const size_t n = angs.size();
        for (size_t i = 0; i < n; ++i)
        {
            double gap = angs[(i + 1) % n] - angs[i];
            if (i + 1 == n)
                gap += 2.0 * kPi;
            if (gap > best_gap)
            {
                best_gap = gap;
                best_start = angs[i];
            }
        }
        return best_start + 0.5 * best_gap;
    }

    static SmVector3d LargestGapDir(const SmPoint3d& o,
                                    const SmVector3d& z,
                                    const SmVector3d& x,
                                    const std::vector<SmPoint3d>& pts)
    {
        SmVector3d xn = x - z * x.Dot(z);
        if (xn.Length() < 1e-12)
        {
            const SmVector3d ref = (std::fabs(z.x) < 0.9) ? SmVector3d(1.0, 0.0, 0.0)
                                                          : SmVector3d(0.0, 1.0, 0.0);
            xn = z * ref;
        }
        xn.Unitize();
        SmVector3d yn = z * xn;
        yn.Unitize();

        std::vector<double> angs;
        angs.reserve(pts.size());
        for (const SmPoint3d& p : pts)
        {
            const SmVector3d d = p - o;
            const SmVector3d r = d - z * d.Dot(z);
            if (r.Length() < 1e-9 * std::max(1.0, d.Length()))
                continue;
            angs.push_back(std::atan2(r.Dot(yn), r.Dot(xn)));
        }
        if (angs.empty())
            return xn;
        const double mid = LargestGapAngle(std::move(angs));
        SmVector3d dir = xn * std::cos(mid) + yn * std::sin(mid);
        dir.Unitize();
        return dir;
    }

    static double TubeWindowStart(double v0_deg)
    {
        if (std::fabs(v0_deg) < 1e-9 || v0_deg <= -360.0 + 1e-9)
            return 0.0;
        return (v0_deg > 0.0) ? (v0_deg - 360.0) : v0_deg;
    }

    SmSurface* BuildSurface(int64_t id,
                            const std::vector<SmPoint3d>& face_pts,
                            bool flip_open_normal = false,
                            bool* out_flipped_in_place = nullptr,
                            const SmVector3d* forced_z = nullptr,
                            const SmVector3d* forced_x = nullptr,
                            const double* forced_v_start = nullptr,
                            bool allow_gap_seam = true)
    {
        if (out_flipped_in_place)
            *out_flipped_in_place = false;
        const auto* ent = model.Find(id);
        if (!ent)
            return nullptr;

        auto orient_periodic = [&](SmAxis2Placement& pl) {
            SmVector3d z = forced_z ? *forced_z : pl.GetZAxis();
            z.Unitize();
            SmVector3d x = pl.GetXAxis();
            if (forced_x)
            {
                x = *forced_x - z * forced_x->Dot(z);
                if (x.Length() > 1e-12)
                    x.Unitize();
                else
                    x = pl.GetXAxis();
            }
            else if (allow_gap_seam && !face_pts.empty())
            {
                x = LargestGapDir(pl.GetOrigin(), z, x, face_pts);
            }
            SmAxis2Placement oriented;
            if (oriented.SetSTEPCanonical(pl.GetOrigin(), z, x) == SM_SUCCESS)
                pl = oriented;
        };

        if (const auto* rec = ent->FindRecord("PLANE"))
        {
            int64_t pl_id = 0;
            if (!p21::GetRef(rec->params, 1, pl_id))
                return nullptr;
            SmAxis2Placement pl;
            if (!ReadAxis2Placement3d(pl_id, pl))
                return nullptr;
            if (flip_open_normal)
            {
                SmAxis2Placement flipped;
                if (flipped.SetSTEPCanonical(pl.GetOrigin(), -pl.GetZAxis(), pl.GetXAxis()) == SM_SUCCESS)
                    pl = flipped;
                else
                    pl = SmAxis2Placement(pl.GetOrigin(), pl.GetXAxis(), -pl.GetYAxis());
                if (out_flipped_in_place)
                    *out_flipped_in_place = true;
            }
            SmPlane* plane = nullptr;
            if (SmPlane::CreateCanonical(ctx, pl, plane) != SM_SUCCESS || !plane)
                return nullptr;
            if (!face_pts.empty())
            {
                const SmPoint3d o = pl.GetOrigin();
                const SmVector3d x = pl.GetXAxis();
                const SmVector3d y = pl.GetYAxis();
                double u0 = std::numeric_limits<double>::max();
                double u1 = -std::numeric_limits<double>::max();
                double v0 = std::numeric_limits<double>::max();
                double v1 = -std::numeric_limits<double>::max();
                for (const SmPoint3d& p : face_pts)
                {
                    const SmVector3d d = p - o;
                    const double u = d.Dot(x);
                    const double v = d.Dot(y);
                    u0 = std::min(u0, u);
                    u1 = std::max(u1, u);
                    v0 = std::min(v0, v);
                    v1 = std::max(v1, v);
                }
                const double du = std::max(1.0, 0.2 * (u1 - u0));
                const double dv = std::max(1.0, 0.2 * (v1 - v0));
                plane->AdjustSTEPUVDomain(SmExtent2d(u0 - du, v0 - dv, u1 + du, v1 + dv));
            }
            return plane;
        }

        if (const auto* rec = ent->FindRecord("CYLINDRICAL_SURFACE"))
        {
            int64_t pl_id = 0;
            double radius = 0.0;
            if (!p21::GetRef(rec->params, 1, pl_id) || !p21::GetDouble(rec->params, 2, radius))
                return nullptr;
            SmAxis2Placement pl;
            if (!ReadAxis2Placement3d(pl_id, pl))
                return nullptr;
            orient_periodic(pl);
            SmCylinder* cyl = nullptr;
            if (SmCylinder::CreateCanonical(ctx, pl, radius * length_scale, cyl) != SM_SUCCESS || !cyl)
                return nullptr;
            if (!face_pts.empty())
            {
                const SmPoint3d o = pl.GetOrigin();
                const SmVector3d z = pl.GetZAxis();
                double h0 = std::numeric_limits<double>::max();
                double h1 = -std::numeric_limits<double>::max();
                for (const SmPoint3d& p : face_pts)
                {
                    const double h = (p - o).Dot(z);
                    h0 = std::min(h0, h);
                    h1 = std::max(h1, h);
                }
                const double dh = std::max(1.0, 0.2 * (h1 - h0));
                cyl->AdjustSTEPUVDomain(SmExtent2d(0.0, h0 - dh, 360.0, h1 + dh));
            }
            return cyl;
        }

        if (const auto* rec = ent->FindRecord("CONICAL_SURFACE"))
        {
            int64_t pl_id = 0;
            double radius = 0.0, semi_angle = 0.0;
            if (!p21::GetRef(rec->params, 1, pl_id) || !p21::GetDouble(rec->params, 2, radius) ||
                !p21::GetDouble(rec->params, 3, semi_angle))
                return nullptr;
            SmAxis2Placement pl;
            if (!ReadAxis2Placement3d(pl_id, pl))
                return nullptr;
            orient_periodic(pl);

            double r = radius * length_scale;
            double semi_rad = semi_angle * model.units.angle_to_rad;
            if (semi_rad < 0.0)
            {
                SmAxis2Placement flipped;
                if (flipped.SetSTEPCanonical(pl.GetOrigin(), -pl.GetZAxis(), pl.GetXAxis()) == SM_SUCCESS)
                    pl = flipped;
                else
                    pl.SetCanonical(pl.GetOrigin(), pl.GetXAxis(), -pl.GetYAxis());
                semi_rad = -semi_rad;
            }

            // Build a bounded cone from its bottom and top radii when face points give height bounds
            if (!face_pts.empty())
            {
                const SmPoint3d o = pl.GetOrigin();
                const SmVector3d z = pl.GetZAxis();
                const SmVector3d x = pl.GetXAxis();
                double h0 = std::numeric_limits<double>::max();
                double h1 = -std::numeric_limits<double>::max();
                for (const SmPoint3d& p : face_pts)
                {
                    const double h = (p - o).Dot(z);
                    h0 = std::min(h0, h);
                    h1 = std::max(h1, h);
                }
                const double t = std::tan(semi_rad);
                if (h1 > h0 + 1e-9 && t > 1e-12)
                {
                    const double dh = 0.1 * (h1 - h0);
                    const double apex_h = -r / t;
                    const double lo = std::max(apex_h, h0 - dh);
                    const double hi = h1 + dh;
                    if (hi > lo + 1e-9)
                    {
                        const double r0 = std::max(0.0, r + lo * t);
                        const double r1 = std::max(0.0, r + hi * t);
                        SmAxis2Placement a;
                        if (a.SetSTEPCanonical(o + z * lo, z, x) == SM_SUCCESS)
                        {
                            SmCone* cone = nullptr;
                            if (SmCone::CreateCanonical(ctx, a, r0, r1, hi - lo, cone) == SM_SUCCESS && cone)
                                return cone;
                        }
                    }
                }
            }

            SmCone* cone = nullptr;
            const SmStatus st = SmCone::CreateCanonical(ctx, pl, r, semi_rad * kRadToDeg, cone);
            return (st == SM_SUCCESS) ? cone : nullptr;
        }

        if (const auto* rec = ent->FindRecord("SPHERICAL_SURFACE"))
        {
            int64_t pl_id = 0;
            double radius = 0.0;
            if (!p21::GetRef(rec->params, 1, pl_id) || !p21::GetDouble(rec->params, 2, radius))
                return nullptr;
            SmAxis2Placement pl;
            if (!ReadAxis2Placement3d(pl_id, pl))
                return nullptr;
            orient_periodic(pl);
            SmSphere* sph = nullptr;
            const SmStatus st = SmSphere::CreateCanonical(ctx, pl, radius * length_scale, sph);
            return (st == SM_SUCCESS) ? sph : nullptr;
        }

        if (const auto* rec = ent->FindRecord("TOROIDAL_SURFACE"))
        {
            int64_t pl_id = 0;
            double r_maj = 0.0, r_min = 0.0;
            if (!p21::GetRef(rec->params, 1, pl_id) || !p21::GetDouble(rec->params, 2, r_maj) ||
                !p21::GetDouble(rec->params, 3, r_min))
                return nullptr;
            SmAxis2Placement pl;
            if (!ReadAxis2Placement3d(pl_id, pl))
                return nullptr;
            orient_periodic(pl);
            const double major = r_maj * length_scale;
            const double minor = r_min * length_scale;
            SmTorus* tor = nullptr;
            const SmStatus st = SmTorus::CreateCanonical(ctx, pl, major, minor, tor);
            if (st != SM_SUCCESS || !tor)
                return nullptr;
            if (forced_v_start)
            {
                const double v0 = TubeWindowStart(*forced_v_start);
                tor->AdjustSTEPUVDomain(SmExtent2d(0.0, v0, 360.0, v0 + 360.0));
            }
            else if (allow_gap_seam && !face_pts.empty())
            {
                const SmPoint3d o = pl.GetOrigin();
                const SmVector3d z = pl.GetZAxis();
                std::vector<double> v_angs;
                v_angs.reserve(face_pts.size());
                for (const SmPoint3d& p : face_pts)
                {
                    const SmVector3d d = p - o;
                    const double h = d.Dot(z);
                    const double rad = (d - z * h).Length();
                    v_angs.push_back(std::atan2(h, rad - major));
                }
                const double v0 = TubeWindowStart(LargestGapAngle(std::move(v_angs)) * kRadToDeg);
                tor->AdjustSTEPUVDomain(SmExtent2d(0.0, v0, 360.0, v0 + 360.0));
            }
            return tor;
        }

        if (ent->HasRecord("B_SPLINE_SURFACE_WITH_KNOTS") || ent->HasRecord("B_SPLINE_SURFACE"))
        {
            return BuildBSplineSurface(*ent);
        }

        if (const auto* rec = ent->FindRecord("SURFACE_OF_REVOLUTION"))
        {
            int64_t crv_id = 0, axis_id = 0;
            if (!p21::GetRef(rec->params, 1, crv_id) || !p21::GetRef(rec->params, 2, axis_id))
                return nullptr;
            SmCurve* gen_crv = BuildCurve(crv_id);
            auto* bsc = dynamic_cast<SmBSplineCurve*>(gen_crv);
            if (!bsc)
            {
                if (const auto* ln = dynamic_cast<SmLine*>(gen_crv))
                {
                    const SmPoint3d o = ln->GetLinePoint();
                    SmVector3d d = ln->GetLineVector();
                    const double scale = ln->GetLineScale();
                    const double mag = (d.Length() > 1e-12) ? (d.Length() * (scale > 1e-12 ? scale : 1.0)) : 0.0;
                    if (mag > 1e-12)
                    {
                        d.Unitize();
                        double s0 = 0.0, s1 = mag;
                        if (!face_pts.empty())
                        {
                            double lo = std::numeric_limits<double>::max();
                            double hi = -std::numeric_limits<double>::max();
                            for (const SmPoint3d& p : face_pts)
                            {
                                const double s = (p - o).Dot(d);
                                lo = std::min(lo, s);
                                hi = std::max(hi, s);
                            }
                            if (hi > lo + 1e-9)
                            {
                                const double pad = 0.05 * (hi - lo);
                                s0 = lo - pad;
                                s1 = hi + pad;
                            }
                        }
                        const SmPoint3d p0 = o + d * s0;
                        const SmPoint3d p1 = o + d * s1;
                        SmTArray<SmPoint3d> cps(2);
                        cps[0] = p0;
                        cps[1] = p1;
                        SmTArray<ULONG> mults(2);
                        mults[0] = 2; mults[1] = 2;
                        SmTArray<double> knots(2);
                        knots[0] = s0 / mag; knots[1] = s1 / mag;
                        SmBSplineCurve::CreateCanonical(
                            ctx, 3, 1, cps, SM_CF_UNSPECIFIED, mults, knots, SM_KT_UNSPECIFIED, nullptr, nullptr, bsc);
                    }
                }
                delete gen_crv;
                if (!bsc)
                {
                    return nullptr;
                }
            }
            const auto* ax_ent = model.Find(axis_id);
            const auto* ax_rec = ax_ent ? ax_ent->FindRecord("AXIS1_PLACEMENT") : nullptr;
            if (!ax_rec || ax_rec->params.size() < 2)
            {
                delete bsc;
                return nullptr;
            }
            int64_t pt_id = 0, dir_id = 0;
            if (!p21::GetRef(ax_rec->params, 1, pt_id))
            {
                delete bsc;
                return nullptr;
            }
            SmPoint3d ax_pt;
            if (!ReadPoint(pt_id, ax_pt))
            {
                delete bsc;
                return nullptr;
            }
            SmVector3d ax_dir(0.0, 0.0, 1.0);
            if (p21::GetRef(ax_rec->params, 2, dir_id))
                ReadDirection(dir_id, ax_dir);
            ax_dir.Unitize();

            // Rotate generator curve about the revolution axis so the surface seam lies on the
            // face's seam edge (forced_x) or in the largest angular gap outside the face.
            if (forced_x || (allow_gap_seam && !face_pts.empty()))
            {
                ULONG dim = 3, deg = 0;
                SmBSplineCurveForm form = SM_CF_UNSPECIFIED;
                SmTArray<SmPoint3d> cps;
                SmTArray<ULONG> mults;
                SmTArray<double> knots;
                SmKnotType kt = SM_KT_UNSPECIFIED;
                SmTArray<double> weights;
                if (bsc->GetCanonical(dim, deg, cps, form, mults, knots, kt, weights) == SM_SUCCESS && cps.GetSize() > 0)
                {
                    SmVector3d gen_ref(0.0, 0.0, 0.0);
                    double best_r = -1.0;
                    for (ULONG i = 0; i < cps.GetSize(); ++i)
                    {
                        const SmVector3d d = cps[i] - ax_pt;
                        const SmVector3d r = d - ax_dir * d.Dot(ax_dir);
                        const double rl = r.Length();
                        if (rl > best_r)
                        {
                            best_r = rl;
                            gen_ref = r;
                        }
                    }
                    if (best_r > 1e-12)
                    {
                        gen_ref.Unitize();
                        SmVector3d target = gen_ref;
                        if (forced_x)
                        {
                            SmVector3d fx = *forced_x - ax_dir * forced_x->Dot(ax_dir);
                            if (fx.Length() > 1e-12)
                            {
                                fx.Unitize();
                                target = fx;
                            }
                        }
                        else
                        {
                            target = LargestGapDir(ax_pt, ax_dir, gen_ref, face_pts);
                        }
                        const double sin_a = (gen_ref * target).Dot(ax_dir);
                        const double cos_a = gen_ref.Dot(target);
                        const double angle = std::atan2(sin_a, cos_a);
                        if (std::fabs(angle) > 1e-9)
                        {
                            const double c = std::cos(angle);
                            const double s = std::sin(angle);
                            for (ULONG i = 0; i < cps.GetSize(); ++i)
                            {
                                const SmVector3d v = cps[i] - ax_pt;
                                const SmVector3d rv = v * c + (ax_dir * v) * s + ax_dir * (ax_dir.Dot(v) * (1.0 - c));
                                cps[i] = ax_pt + rv;
                            }
                            SmBSplineCurve* rot = nullptr;
                            const SmTArray<double>* p_w = (weights.GetSize() == cps.GetSize()) ? &weights : nullptr;
                            if (SmBSplineCurve::CreateCanonical(
                                    ctx, dim, deg, cps, form, mults, knots, kt, p_w, nullptr, rot) == SM_SUCCESS && rot)
                            {
                                delete bsc;
                                bsc = rot;
                            }
                        }
                    }
                }
            }

            SmSurfOfRevolution* rev = nullptr;
            const SmStatus st = SmSurfOfRevolution::CreateCanonical(ctx, bsc, ax_pt, ax_dir, rev);
            if (st != SM_SUCCESS || !rev)
            {
                delete bsc;
                return nullptr;
            }
            return rev;
        }

        if (const auto* rec = ent->FindRecord("SURFACE_OF_LINEAR_EXTRUSION"))
        {
            int64_t crv_id = 0, vec_id = 0;
            if (!p21::GetRef(rec->params, 1, crv_id) || !p21::GetRef(rec->params, 2, vec_id))
                return nullptr;
            SmCurve* gen_crv = BuildCurve(crv_id);
            auto* bsc = dynamic_cast<SmBSplineCurve*>(gen_crv);
            if (!bsc)
            {
                delete gen_crv;
                return nullptr;
            }
            SmVector3d dir(0.0, 0.0, 1.0);
            double mag = 1.0;
            if (!ReadVector(vec_id, dir, mag))
            {
                delete bsc;
                return nullptr;
            }
            const SmVector3d ext_vec = dir * mag;
            SmSurfOfExtrusion* ext = nullptr;
            const SmStatus st = SmSurfOfExtrusion::CreateCanonical(ctx, bsc, ext_vec, ext);
            if (st != SM_SUCCESS || !ext)
            {
                delete bsc;
                return nullptr;
            }
            if (!face_pts.empty() && ext_vec.Length() > 1e-12)
            {
                SmPoint3d c0;
                bsc->EvaluatePoint(bsc->GetNaturalInterval().GetMin(), c0);
                const double inv_len2 = 1.0 / ext_vec.Dot(ext_vec);
                double v0 = std::numeric_limits<double>::max();
                double v1 = -std::numeric_limits<double>::max();
                for (const SmPoint3d& p : face_pts)
                {
                    const double v = (p - c0).Dot(ext_vec) * inv_len2;
                    v0 = std::min(v0, v);
                    v1 = std::max(v1, v);
                }
                const double dv = std::max(0.5, 0.2 * (v1 - v0));
                const SmExtent2d dom = ext->GetSTEPUVDomain();
                ext->AdjustSTEPUVDomain(SmExtent2d(dom.GetUMin(), v0 - dv, dom.GetUMax(), v1 + dv));
            }
            return ext;
        }

        if (const auto* rec = ent->FindRecord("OFFSET_SURFACE"))
        {
            int64_t basis_id = 0;
            double dist = 0.0;
            if (!p21::GetRef(rec->params, 1, basis_id) || !p21::GetDouble(rec->params, 2, dist))
                return nullptr;
            SmSurface* basis = BuildSurface(basis_id, face_pts);
            if (!basis)
                return nullptr;
            return new (ctx) SmOffsetSurface(dist * length_scale, *basis, TRUE);
        }

        return nullptr;
    }

    // ---- Shell -> SmBrep via SmBrepConstructor ----

    struct EdgeSpec
    {
        int64_t v0_id = 0;
        int64_t v1_id = 0;
        int64_t curve_id = 0;
        bool same_sense = true;
        SmPoint3d p0;
        SmPoint3d p1;
    };

    struct MadeTopo
    {
        std::unordered_map<int64_t, SmEdge*> edges;
        std::unordered_map<int64_t, EdgeSpec> edge_specs;
        std::vector<int64_t> edge_order;
        std::unordered_map<int64_t, SmVertex*> vertices;
        std::unordered_map<int64_t, SmCurve*> synthetic_curves;
        std::unordered_set<int64_t> pinned_edges;
        int64_t next_synthetic_id = -1;

        ~MadeTopo()
        {
            for (auto& kv : synthetic_curves)
                delete kv.second;
        }

        SmVertex* FindVertex(int64_t v_id) const
        {
            const auto it = vertices.find(v_id);
            return (it != vertices.end()) ? it->second : nullptr;
        }
    };

    bool ReadEdgeSpec(int64_t ec_id, EdgeSpec& out) const
    {
        const auto* ent = model.Find(ec_id);
        if (!ent)
            return false;
        const auto* rec = ent->FindRecord("EDGE_CURVE");
        if (!rec || rec->params.size() < 5)
            return false;
        if (!p21::GetRef(rec->params, 1, out.v0_id) ||
            !p21::GetRef(rec->params, 2, out.v1_id) ||
            !p21::GetRef(rec->params, 3, out.curve_id))
            return false;
        out.same_sense = true;
        p21::GetBool(rec->params, 4, out.same_sense);
        if (!ReadVertexPoint(out.v0_id, out.p0) || !ReadVertexPoint(out.v1_id, out.p1))
            return false;
        return true;
    }

    struct LoopEdgeUse
    {
        int64_t ec_id = 0;
        bool forward = true;
    };

    struct ParsedLoop
    {
        bool is_vertex_loop = false;
        bool is_outer = false;
        int64_t vertex_id = 0;
        SmPoint3d vertex_pt;
        std::vector<LoopEdgeUse> uses;
    };

    struct CircleInfo
    {
        SmPoint3d center;
        SmVector3d z;
        SmVector3d x;
        double radius = 0.0;
        bool full = false;
    };

    bool ReadEdgeCircleInfo(const EdgeSpec& spec, CircleInfo& out) const
    {
        const int64_t c_id = UnwrapCurveId(spec.curve_id);
        const auto* ent = model.Find(c_id);
        const auto* rec = ent ? ent->FindRecord("CIRCLE") : nullptr;
        if (!rec)
            return false;
        int64_t pl_id = 0;
        double radius = 0.0;
        if (!p21::GetRef(rec->params, 1, pl_id) || !p21::GetDouble(rec->params, 2, radius))
            return false;
        SmAxis2Placement pl;
        if (!ReadAxis2Placement3d(pl_id, pl))
            return false;
        out.center = pl.GetOrigin();
        out.z = spec.same_sense ? pl.GetZAxis() : -pl.GetZAxis();
        out.z.Unitize();
        out.radius = radius * length_scale;
        SmVector3d x = spec.p0 - out.center;
        x = x - out.z * x.Dot(out.z);
        if (x.Length() < 1e-12)
            x = pl.GetXAxis();
        x.Unitize();
        out.x = x;
        out.full = (spec.v0_id == spec.v1_id);
        return true;
    }

    // Matches smlibpy _add_seams: periodic analytic surfaces bounded by 1-2 coaxial full-circle
    // loops (plus optional vertex loop) without a seam edge require an explicit seam edge for SMLib.
    bool TryAddPeriodicSeam(int64_t srf_id,
                            bool face_same_sense,
                            std::vector<ParsedLoop>& loops,
                            MadeTopo& made,
                            SmVector3d& out_z,
                            SmVector3d& out_x)
    {
        const auto* s_ent = model.Find(srf_id);
        if (!s_ent)
            return false;

        enum class Kind { None, Cylinder, Cone, Sphere, Torus };
        Kind kind = Kind::None;
        int64_t pl_id = 0;
        double r_param = 0.0, semi_rad = 0.0, r_maj = 0.0, r_min = 0.0;

        if (const auto* rec = s_ent->FindRecord("CYLINDRICAL_SURFACE"))
        {
            if (!p21::GetRef(rec->params, 1, pl_id) || !p21::GetDouble(rec->params, 2, r_param))
                return false;
            r_param *= length_scale;
            kind = Kind::Cylinder;
        }
        else if (const auto* rec = s_ent->FindRecord("CONICAL_SURFACE"))
        {
            double semi = 0.0;
            if (!p21::GetRef(rec->params, 1, pl_id) || !p21::GetDouble(rec->params, 2, r_param) ||
                !p21::GetDouble(rec->params, 3, semi))
                return false;
            r_param *= length_scale;
            semi_rad = semi * model.units.angle_to_rad;
            kind = Kind::Cone;
        }
        else if (const auto* rec = s_ent->FindRecord("SPHERICAL_SURFACE"))
        {
            if (!p21::GetRef(rec->params, 1, pl_id) || !p21::GetDouble(rec->params, 2, r_param))
                return false;
            r_param *= length_scale;
            kind = Kind::Sphere;
        }
        else if (const auto* rec = s_ent->FindRecord("TOROIDAL_SURFACE"))
        {
            if (!p21::GetRef(rec->params, 1, pl_id) || !p21::GetDouble(rec->params, 2, r_maj) ||
                !p21::GetDouble(rec->params, 3, r_min))
                return false;
            r_maj *= length_scale;
            r_min *= length_scale;
            kind = Kind::Torus;
        }
        else
        {
            return false;
        }

        SmAxis2Placement s_pl;
        if (!ReadAxis2Placement3d(pl_id, s_pl))
            return false;

        struct CircLoop { int64_t ec_id; bool fwd; CircleInfo info; };
        std::vector<CircLoop> circles;
        std::vector<std::pair<int64_t, SmPoint3d>> vloops;

        for (const ParsedLoop& pl : loops)
        {
            if (pl.is_vertex_loop)
            {
                vloops.emplace_back(pl.vertex_id, pl.vertex_pt);
                continue;
            }
            if (pl.uses.size() != 1)
                return false;
            const auto& u = pl.uses[0];
            auto it = made.edge_specs.find(u.ec_id);
            if (it == made.edge_specs.end())
                return false;
            CircleInfo ci;
            if (!ReadEdgeCircleInfo(it->second, ci) || !ci.full)
                return false;
            circles.push_back({u.ec_id, u.forward, ci});
        }
        if (circles.empty() || circles.size() + vloops.size() > 2)
            return false;

        const SmPoint3d o = s_pl.GetOrigin();
        SmVector3d z = (kind == Kind::Sphere) ? circles[0].info.z : s_pl.GetZAxis();
        z.Unitize();

        for (const auto& cl : circles)
        {
            const SmVector3d d = cl.info.center - o;
            if (std::fabs(std::fabs(cl.info.z.Dot(z)) - 1.0) > 1e-6)
                return false;
            if ((d - z * d.Dot(z)).Length() > 1e-6 * std::max(1.0, cl.info.radius))
                return false;
        }

        // Anchor seam at a pinned circle if present, else the first circle
        size_t anchor_idx = 0;
        for (size_t i = 0; i < circles.size(); ++i)
        {
            if (made.pinned_edges.count(circles[i].ec_id) || made.edges.count(circles[i].ec_id))
            {
                anchor_idx = i;
                break;
            }
        }
        const SmPoint3d p_anchor = circles[anchor_idx].info.center +
                                   circles[anchor_idx].info.x * circles[anchor_idx].info.radius;
        SmVector3d sdir = (p_anchor - o) - z * (p_anchor - o).Dot(z);
        if (sdir.Length() < 1e-12)
            return false;
        sdir.Unitize();

        // Verify or align all circles' start directions to sdir
        std::vector<std::pair<size_t, SmVector3d>> moves;
        for (size_t i = 0; i < circles.size(); ++i)
        {
            SmVector3d x = sdir - circles[i].info.z * sdir.Dot(circles[i].info.z);
            if (x.Length() < 1e-12)
                return false;
            x.Unitize();
            const bool is_pinned = made.pinned_edges.count(circles[i].ec_id) ||
                                   made.edges.count(circles[i].ec_id);
            if (!is_pinned)
            {
                moves.emplace_back(i, x);
            }
            else if ((x - circles[i].info.x).Length() > 1e-6)
            {
                return false; // two pinned circles fixed at different angles
            }
        }
        for (const auto& [idx, new_x] : moves)
        {
            circles[idx].info.x = new_x;
            auto& sp = made.edge_specs[circles[idx].ec_id];
            sp.p0 = circles[idx].info.center + new_x * circles[idx].info.radius;
            sp.p1 = sp.p0;
        }

        auto surface_normal = [&](const SmPoint3d& p) -> SmVector3d {
            const SmVector3d r = p - o;
            SmVector3d radial = r - z * r.Dot(z);
            if (radial.Length() > 1e-12)
                radial.Unitize();
            SmVector3d n = radial;
            if (kind == Kind::Sphere)
            {
                n = r;
            }
            else if (kind == Kind::Torus)
            {
                n = p - (o + radial * r_maj);
            }
            else if (kind == Kind::Cone)
            {
                n = radial * std::cos(semi_rad) - z * std::sin(semi_rad);
            }
            if (n.Length() > 1e-12)
                n.Unitize();
            return face_same_sense ? n : -n;
        };

        const auto& c0 = circles[0];
        const SmPoint3d pa = c0.info.center + c0.info.x * c0.info.radius;
        SmVector3d tangent = (c0.info.z * c0.info.x) * (c0.fwd ? 1.0 : -1.0);
        if (tangent.Length() > 1e-12)
            tangent.Unitize();
        SmVector3d into = surface_normal(pa) * tangent;
        if (into.Length() > 1e-12)
            into.Unitize();

        SmPoint3d pb;
        int64_t seam_v1 = 0;
        if (circles.size() == 2)
        {
            pb = circles[1].info.center + circles[1].info.x * circles[1].info.radius;
            seam_v1 = made.edge_specs.at(circles[1].ec_id).v0_id;
        }
        else if (!vloops.empty())
        {
            pb = vloops[0].second;
            seam_v1 = vloops[0].first;
        }
        else if (kind == Kind::Cone && std::fabs(semi_rad) > 1e-12)
        {
            pb = o - z * (r_param / std::tan(semi_rad));
            seam_v1 = made.next_synthetic_id--;
        }
        else if (kind == Kind::Sphere)
        {
            pb = o + z * ((into.Dot(z) > 0.0) ? r_param : -r_param);
            seam_v1 = made.next_synthetic_id--;
        }
        else
        {
            return false;
        }

        SmCurve* seam_crv = nullptr;
        if (kind == Kind::Cylinder || kind == Kind::Cone)
        {
            if ((pb - pa).Length() < 1e-12)
                return false;
            SmLine* ln = nullptr;
            if (SmLine::CreateLineSegment(ctx, 3, pa, pb, ln, nullptr) != SM_SUCCESS || !ln)
                return false;
            seam_crv = ln;
        }
        else
        {
            const SmPoint3d arc_c = (kind == Kind::Sphere) ? o : (o + sdir * r_maj);
            SmVector3d ax = pa - arc_c;
            const double arc_r = ax.Length();
            if (arc_r < 1e-12)
                return false;
            ax.Unitize();
            SmVector3d az = ax * into;
            if (az.Length() < 1e-12)
                return false;
            az.Unitize();
            SmVector3d ay = az * ax;
            ay.Unitize();
            const SmVector3d d = pb - arc_c;
            double sweep = std::atan2(d.Dot(ay), d.Dot(ax)) * kRadToDeg;
            sweep = std::fmod(sweep + 360.0, 360.0);
            if (sweep < 1e-9)
                sweep = 360.0;
            SmAxis2Placement arc_pl;
            if (arc_pl.SetSTEPCanonical(arc_c, az, ax) != SM_SUCCESS)
                arc_pl.SetCanonical(arc_c, ax, ay);
            SmExtent1d ivl(0.0, sweep);
            SmCircle* arc = nullptr;
            if (SmCircle::CreateCanonical(ctx, arc_pl, arc_r, arc,
                                          (sweep < 360.0 - 1e-9) ? &ivl : nullptr, nullptr) != SM_SUCCESS || !arc)
                return false;
            seam_crv = arc;
        }

        const int64_t seam_id = made.next_synthetic_id--;
        EdgeSpec seam_spec;
        seam_spec.v0_id = made.edge_specs.at(c0.ec_id).v0_id;
        seam_spec.v1_id = seam_v1;
        seam_spec.curve_id = seam_id;
        seam_spec.same_sense = true;
        seam_spec.p0 = pa;
        seam_spec.p1 = pb;
        made.edge_specs[seam_id] = seam_spec;
        made.synthetic_curves[seam_id] = seam_crv;
        for (const auto& cl : circles)
            made.pinned_edges.insert(cl.ec_id);

        ParsedLoop stitched;
        stitched.is_outer = true;
        stitched.uses.push_back({c0.ec_id, c0.fwd});
        stitched.uses.push_back({seam_id, true});
        if (circles.size() == 2)
            stitched.uses.push_back({circles[1].ec_id, circles[1].fwd});
        stitched.uses.push_back({seam_id, false});

        loops.clear();
        loops.push_back(std::move(stitched));
        out_z = z;
        out_x = sdir;
        return true;
    }

    // Ported from solidcraft (assembly/touching.rs): join loops of one face that touch
    // at a single shared vertex into one loop passing through that vertex twice, because
    // SMLib rejects faces whose separate loops share a vertex.
    static bool JoinTouchingLoops(std::vector<ParsedLoop>& loops, const MadeTopo& made)
    {
        if (loops.size() < 2)
            return false;

        std::vector<size_t> edge_loop_indices;
        edge_loop_indices.reserve(loops.size());
        for (size_t i = 0; i < loops.size(); ++i)
        {
            if (!loops[i].is_vertex_loop && !loops[i].uses.empty())
                edge_loop_indices.push_back(i);
        }
        const size_t count = edge_loop_indices.size();
        if (count < 2)
            return false;

        // Gather start vertex IDs for each edge-use in each edge loop.
        std::vector<std::vector<int64_t>> starts(count);
        std::unordered_map<int64_t, std::vector<std::pair<size_t, size_t>>> passes;
        size_t outer_pos = count;
        for (size_t l = 0; l < count; ++l)
        {
            const ParsedLoop& pl = loops[edge_loop_indices[l]];
            if (pl.is_outer && outer_pos == count)
                outer_pos = l;
            starts[l].reserve(pl.uses.size());
            for (size_t k = 0; k < pl.uses.size(); ++k)
            {
                const auto& u = pl.uses[k];
                const auto it = made.edge_specs.find(u.ec_id);
                if (it == made.edge_specs.end())
                {
                    starts[l].push_back(0);
                    continue;
                }
                const int64_t vid = u.forward ? it->second.v0_id : it->second.v1_id;
                starts[l].push_back(vid);
                if (vid != 0)
                    passes[vid].emplace_back(l, k);
            }
        }

        // Union-find over edge loops that touch at shared vertices.
        std::vector<size_t> parent(count);
        for (size_t i = 0; i < count; ++i)
            parent[i] = i;
        auto find_root = [&](size_t x) -> size_t {
            while (parent[x] != x)
            {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            return x;
        };

        std::vector<bool> blocked(count, false);
        std::unordered_map<uint64_t, std::pair<size_t, size_t>> partner;
        auto key_lk = [](size_t l, size_t k) -> uint64_t {
            return (static_cast<uint64_t>(l) << 32) | static_cast<uint64_t>(k);
        };

        bool any_touch = false;
        for (const auto& [vid, at] : passes)
        {
            if (at.size() < 2)
                continue;
            const size_t first = at[0].first;
            bool same_loop = true;
            for (const auto& p : at)
            {
                if (p.first != first)
                {
                    same_loop = false;
                    break;
                }
            }
            if (same_loop)
                continue;
            any_touch = true;

            const bool is_pair = (at.size() == 2);
            const bool ring = is_pair && (find_root(at[0].first) == find_root(at[1].first));
            const size_t root = find_root(first);
            for (const auto& p : at)
            {
                const size_t other = find_root(p.first);
                if (other != root)
                {
                    const bool was = blocked[other];
                    parent[other] = root;
                    if (was)
                        blocked[root] = true;
                }
            }
            if (is_pair && !ring)
            {
                partner[key_lk(at[0].first, at[0].second)] = at[1];
                partner[key_lk(at[1].first, at[1].second)] = at[0];
            }
            else
            {
                blocked[root] = true;
            }
        }
        if (!any_touch)
            return false;

        // Pick the staying loop per unblocked connected component (preferring outer loop).
        std::unordered_map<size_t, size_t> stays;
        for (size_t l = 0; l < count; ++l)
        {
            const size_t root = find_root(l);
            if (blocked[root])
                continue;
            auto it = stays.find(root);
            if (it == stays.end())
                stays.emplace(root, l);
            else if (outer_pos == l)
                it->second = l;
        }

        std::vector<bool> visited(count, false);
        std::vector<bool> gone(loops.size(), false);
        bool did_join = false;

        for (const auto& [root, stay] : stays)
        {
            (void)root;
            std::vector<std::pair<size_t, size_t>> walk;
            struct Frame { size_t l; size_t from; size_t done; };
            std::vector<Frame> stack;
            stack.push_back({stay, 0, 0});
            visited[stay] = true;

            while (!stack.empty())
            {
                Frame cur = stack.back();
                stack.pop_back();
                const size_t n = starts[cur.l].size();
                while (cur.done < n)
                {
                    const size_t round = cur.from + cur.done;
                    const size_t pos = (round < n) ? round : (round - n);
                    const auto pit = partner.find(key_lk(cur.l, pos));
                    if (pit != partner.end() && !visited[pit->second.first])
                    {
                        visited[pit->second.first] = true;
                        stack.push_back(cur);
                        stack.push_back({pit->second.first, pit->second.second, 0});
                        break;
                    }
                    walk.emplace_back(cur.l, pos);
                    ++cur.done;
                }
            }

            bool merged_other = false;
            for (const auto& [wl, wk] : walk)
            {
                (void)wk;
                if (wl != stay)
                {
                    merged_other = true;
                    break;
                }
            }
            if (!merged_other)
                continue;

            std::vector<LoopEdgeUse> merged_uses;
            merged_uses.reserve(walk.size());
            for (const auto& [wl, wk] : walk)
            {
                merged_uses.push_back(loops[edge_loop_indices[wl]].uses[wk]);
                if (wl != stay)
                    gone[edge_loop_indices[wl]] = true;
            }
            loops[edge_loop_indices[stay]].uses = std::move(merged_uses);
            did_join = true;
        }

        if (!did_join)
            return false;

        std::vector<ParsedLoop> kept;
        kept.reserve(loops.size());
        for (size_t i = 0; i < loops.size(); ++i)
        {
            if (!gone[i])
                kept.push_back(std::move(loops[i]));
        }
        loops = std::move(kept);
        return true;
    }

    static bool HasSeamLoop(const std::vector<ParsedLoop>& loops)
    {
        for (const ParsedLoop& pl : loops)
        {
            if (pl.is_vertex_loop || pl.uses.size() < 2)
                continue;
            std::unordered_map<int64_t, int> counts;
            for (const auto& u : pl.uses)
            {
                if (++counts[u.ec_id] > 1)
                    return true;
            }
        }
        return false;
    }

    bool FindSeamEdgeDirection(const std::vector<ParsedLoop>& loops,
                               const MadeTopo& made,
                               const SmPoint3d& o,
                               const SmVector3d& z,
                               SmVector3d& out_dir)
    {
        for (const ParsedLoop& pl : loops)
        {
            if (pl.is_vertex_loop || pl.uses.size() < 2)
                continue;
            std::unordered_map<int64_t, int> counts;
            for (const auto& u : pl.uses)
                ++counts[u.ec_id];
            for (const auto& [ec_id, cnt] : counts)
            {
                if (cnt < 2)
                    continue;
                const auto it = made.edge_specs.find(ec_id);
                if (it == made.edge_specs.end())
                    continue;
                std::vector<SmPoint3d> pts;
                if (SmCurve* tmp = BuildEdgeCurve(it->second.curve_id, it->second.p0, it->second.p1,
                                                  it->second.v0_id == it->second.v1_id, it->second.same_sense))
                {
                    const SmExtent1d ivl = tmp->GetNaturalInterval();
                    const double t0 = ivl.GetMin(), t1 = ivl.GetMax();
                    for (int k = 0; k <= 8; ++k)
                    {
                        SmPoint3d sp;
                        if (tmp->EvaluatePoint(t0 + (t1 - t0) * (double(k) / 8.0), sp) == SM_SUCCESS)
                            pts.push_back(sp);
                    }
                    delete tmp;
                }
                else
                {
                    pts = {it->second.p0, it->second.p1};
                }
                SmVector3d ref_dir;
                bool have_ref = false;
                bool consistent = true;
                for (const SmPoint3d& p : pts)
                {
                    const SmVector3d d = p - o;
                    SmVector3d r = d - z * d.Dot(z);
                    if (r.Length() <= 1e-9 * std::max(1.0, d.Length()))
                        continue;
                    r.Unitize();
                    if (!have_ref)
                    {
                        ref_dir = r;
                        have_ref = true;
                    }
                    else if ((r - ref_dir).Length() > 1e-2)
                    {
                        consistent = false;
                        break;
                    }
                }
                if (have_ref && consistent)
                {
                    out_dir = ref_dir;
                    return true;
                }
            }
        }
        return false;
    }

    bool FindTorusTubeSeam(const std::vector<ParsedLoop>& loops,
                           const MadeTopo& made,
                           const SmPoint3d& o,
                           const SmVector3d& z,
                           double major,
                           double& out_v_deg) const
    {
        auto tube_angle = [&](const SmPoint3d& p) -> double {
            const SmVector3d d = p - o;
            const double h = d.Dot(z);
            const double rad = (d - z * h).Length();
            return std::atan2(h, rad - major);
        };
        for (const ParsedLoop& pl : loops)
        {
            if (pl.is_vertex_loop || pl.uses.size() < 2)
                continue;
            std::unordered_map<int64_t, int> counts;
            for (const auto& u : pl.uses)
                ++counts[u.ec_id];
            for (const auto& [ec_id, cnt] : counts)
            {
                if (cnt < 2)
                    continue;
                const auto it = made.edge_specs.find(ec_id);
                if (it == made.edge_specs.end())
                    continue;
                const double a0 = tube_angle(it->second.p0);
                const double a1 = tube_angle(it->second.p1);
                double diff = std::fmod(a1 - a0 + 3.0 * kPi, 2.0 * kPi) - kPi;
                if (std::fabs(diff) < 1e-4)
                {
                    out_v_deg = a0 * kRadToDeg;
                    return true;
                }
            }
        }
        return false;
    }

    void CollectEdgeSamplePoints(const EdgeSpec& spec, std::vector<SmPoint3d>& pts) const
    {
        const int64_t c_id = UnwrapCurveId(spec.curve_id);
        const auto* ent = model.Find(c_id);
        if (!ent)
            return;

        const bool is_closed_edge = (spec.v0_id != 0 && spec.v0_id == spec.v1_id);
        auto sample_conic_arc = [&](const SmAxis2Placement& pl, double rx, double ry) {
            const SmPoint3d o = pl.GetOrigin();
            const SmVector3d ux = pl.GetXAxis();
            const SmVector3d uy = pl.GetYAxis();
            constexpr int kArcSamples = 8;
            if (is_closed_edge || rx < 1e-12 || ry < 1e-12)
            {
                for (int i = 0; i < kArcSamples; ++i)
                {
                    const double a = (2.0 * kPi * i) / kArcSamples;
                    pts.push_back(o + ux * (rx * std::cos(a)) + uy * (ry * std::sin(a)));
                }
                return;
            }
            const SmVector3d d0 = spec.p0 - o;
            const SmVector3d d1 = spec.p1 - o;
            const double a0 = std::atan2(d0.Dot(uy) / ry, d0.Dot(ux) / rx);
            const double a1 = std::atan2(d1.Dot(uy) / ry, d1.Dot(ux) / rx);
            double sweep = spec.same_sense ? (a1 - a0) : (a0 - a1);
            while (sweep <= 1e-9)
                sweep += 2.0 * kPi;
            while (sweep > 2.0 * kPi + 1e-9)
                sweep -= 2.0 * kPi;
            const double dir = spec.same_sense ? 1.0 : -1.0;
            for (int i = 1; i < kArcSamples; ++i)
            {
                const double t = static_cast<double>(i) / kArcSamples;
                const double a = a0 + dir * sweep * t;
                pts.push_back(o + ux * (rx * std::cos(a)) + uy * (ry * std::sin(a)));
            }
        };

        if (const auto* rec = ent->FindRecord("CIRCLE"))
        {
            int64_t pl_id = 0;
            double radius = 0.0;
            if (p21::GetRef(rec->params, 1, pl_id) && p21::GetDouble(rec->params, 2, radius))
            {
                SmAxis2Placement pl;
                if (ReadAxis2Placement3d(pl_id, pl))
                {
                    const double r = std::fabs(radius) * length_scale;
                    sample_conic_arc(pl, r, r);
                }
            }
            return;
        }

        if (const auto* rec = ent->FindRecord("ELLIPSE"))
        {
            int64_t pl_id = 0;
            double r1 = 0.0, r2 = 0.0;
            if (p21::GetRef(rec->params, 1, pl_id) &&
                p21::GetDouble(rec->params, 2, r1) &&
                p21::GetDouble(rec->params, 3, r2))
            {
                SmAxis2Placement pl;
                if (ReadAxis2Placement3d(pl_id, pl))
                {
                    sample_conic_arc(pl, std::fabs(r1) * length_scale, std::fabs(r2) * length_scale);
                }
            }
            return;
        }

        const auto* bsc = ent->FindRecord("B_SPLINE_CURVE");
        const auto* knots_rec = ent->FindRecord("B_SPLINE_CURVE_WITH_KNOTS");
        const std::vector<p21::Value>* cp_list = nullptr;
        if (bsc)
            cp_list = p21::GetList(bsc->params, 1);
        else if (knots_rec)
            cp_list = p21::GetList(knots_rec->params, 2);
        if (cp_list)
        {
            for (const auto& cp : *cp_list)
            {
                SmPoint3d p;
                if (cp.IsRef() && ReadPoint(cp.ref, p))
                    pts.push_back(p);
            }
        }
    }

    void AddShellFaces(SmBrepConstructor& bc,
                       int64_t shell_id,
                       bool is_closed_solid,
                       bool reversed_shell,
                       MadeTopo& made,
                       BodyAppearance& appearance_out,
                       size_t& faces_added)
    {
        const auto* shell_ent = model.Find(shell_id);
        if (!shell_ent)
            return;
        const auto* shell_rec = shell_ent->FindRecord("CLOSED_SHELL");
        if (!shell_rec)
            shell_rec = shell_ent->FindRecord("OPEN_SHELL");
        if (!shell_rec)
            return;
        const auto* face_refs = p21::GetList(shell_rec->params, 1);
        if (!face_refs || face_refs->empty())
            return;

        // Pre-scan shell edges to mark vertices shared by >1 edge so TryAddPeriodicSeam
        // never moves the start point of a circle whose vertex is pinned by another edge.
        {
            std::unordered_map<int64_t, int> v_uses;
            std::unordered_set<int64_t> seen_ec;
            for (const auto& fref : *face_refs)
            {
                if (!fref.IsRef())
                    continue;
                const auto* f_ent = model.Find(fref.ref);
                const auto* f_rec = f_ent ? f_ent->FindRecord("ADVANCED_FACE") : nullptr;
                const auto* bounds = f_rec ? p21::GetList(f_rec->params, 1) : nullptr;
                if (!bounds)
                    continue;
                for (const auto& br : *bounds)
                {
                    if (!br.IsRef())
                        continue;
                    const auto* b_ent = model.Find(br.ref);
                    if (!b_ent)
                        continue;
                    const auto* b_rec = b_ent->FindRecord("FACE_OUTER_BOUND");
                    if (!b_rec)
                        b_rec = b_ent->FindRecord("FACE_BOUND");
                    int64_t loop_id = 0;
                    if (!b_rec || !p21::GetRef(b_rec->params, 1, loop_id))
                        continue;
                    const auto* l_ent = model.Find(loop_id);
                    const auto* l_rec = l_ent ? l_ent->FindRecord("EDGE_LOOP") : nullptr;
                    const auto* oe_refs = l_rec ? p21::GetList(l_rec->params, 1) : nullptr;
                    if (!oe_refs)
                        continue;
                    for (const auto& oer : *oe_refs)
                    {
                        if (!oer.IsRef())
                            continue;
                        const auto* oe_ent = model.Find(oer.ref);
                        const auto* oe_rec = oe_ent ? oe_ent->FindRecord("ORIENTED_EDGE") : nullptr;
                        int64_t ec_id = 0;
                        if (!oe_rec || !p21::GetRef(oe_rec->params, 3, ec_id))
                            continue;
                        if (!seen_ec.insert(ec_id).second)
                            continue;
                        auto it_spec = made.edge_specs.find(ec_id);
                        if (it_spec == made.edge_specs.end())
                        {
                            EdgeSpec spec;
                            if (!ReadEdgeSpec(ec_id, spec))
                                continue;
                            it_spec = made.edge_specs.emplace(ec_id, spec).first;
                        }
                        ++v_uses[it_spec->second.v0_id];
                        if (it_spec->second.v1_id != it_spec->second.v0_id)
                            ++v_uses[it_spec->second.v1_id];
                    }
                }
            }
            for (int64_t ec_id : seen_ec)
            {
                const auto it = made.edge_specs.find(ec_id);
                if (it != made.edge_specs.end() && v_uses[it->second.v0_id] > 1)
                    made.pinned_edges.insert(ec_id);
            }
        }

        for (const auto& fref : *face_refs)
        {
            if (!fref.IsRef())
                continue;
            const auto* f_ent = model.Find(fref.ref);
            if (!f_ent)
                continue;
            const auto* f_rec = f_ent->FindRecord("ADVANCED_FACE");
            if (!f_rec || f_rec->params.size() < 4)
                continue;

            const auto* bounds = p21::GetList(f_rec->params, 1);
            int64_t srf_id = 0;
            bool face_same_sense = true;
            if (!bounds || bounds->empty() || !p21::GetRef(f_rec->params, 2, srf_id))
                continue;
            p21::GetBool(f_rec->params, 3, face_same_sense);

            // Parse all bounds and collect vertex points for analytic surface domain sizing
            std::vector<ParsedLoop> loops;
            std::vector<SmPoint3d> face_pts;
            for (const auto& br : *bounds)
            {
                if (!br.IsRef())
                    continue;
                const auto* b_ent = model.Find(br.ref);
                if (!b_ent)
                    continue;
                const auto* b_rec = b_ent->FindRecord("FACE_OUTER_BOUND");
                const bool is_outer = (b_rec != nullptr);
                if (!b_rec)
                    b_rec = b_ent->FindRecord("FACE_BOUND");
                if (!b_rec || b_rec->params.size() < 3)
                    continue;

                int64_t loop_id = 0;
                bool bound_ori = true;
                if (!p21::GetRef(b_rec->params, 1, loop_id))
                    continue;
                p21::GetBool(b_rec->params, 2, bound_ori);

                const auto* l_ent = model.Find(loop_id);
                if (!l_ent)
                    continue;

                if (const auto* vl_rec = l_ent->FindRecord("VERTEX_LOOP"))
                {
                    int64_t vp_id = 0;
                    SmPoint3d vpt;
                    if (p21::GetRef(vl_rec->params, 1, vp_id) && ReadVertexPoint(vp_id, vpt))
                    {
                        ParsedLoop pl;
                        pl.is_vertex_loop = true;
                        pl.is_outer = is_outer;
                        pl.vertex_id = vp_id;
                        pl.vertex_pt = vpt;
                        loops.push_back(std::move(pl));
                        face_pts.push_back(vpt);
                    }
                    continue;
                }

                const auto* l_rec = l_ent->FindRecord("EDGE_LOOP");
                if (!l_rec)
                    continue;
                const auto* oe_refs = p21::GetList(l_rec->params, 1);
                if (!oe_refs || oe_refs->empty())
                    continue;

                ParsedLoop pl;
                pl.is_outer = is_outer;
                const size_t n_oe = oe_refs->size();
                for (size_t k = 0; k < n_oe; ++k)
                {
                    const auto& oer = (*oe_refs)[bound_ori ? k : (n_oe - 1 - k)];
                    if (!oer.IsRef())
                        continue;
                    const auto* oe_ent = model.Find(oer.ref);
                    if (!oe_ent)
                        continue;
                    const auto* oe_rec = oe_ent->FindRecord("ORIENTED_EDGE");
                    if (!oe_rec || oe_rec->params.size() < 5)
                        continue;
                    int64_t ec_id = 0;
                    bool oe_ori = true;
                    if (!p21::GetRef(oe_rec->params, 3, ec_id))
                        continue;
                    p21::GetBool(oe_rec->params, 4, oe_ori);

                    auto it_spec = made.edge_specs.find(ec_id);
                    if (it_spec == made.edge_specs.end())
                    {
                        EdgeSpec spec;
                        if (!ReadEdgeSpec(ec_id, spec))
                            continue;
                        it_spec = made.edge_specs.emplace(ec_id, spec).first;
                    }
                    face_pts.push_back(it_spec->second.p0);
                    face_pts.push_back(it_spec->second.p1);
                    CollectEdgeSamplePoints(it_spec->second, face_pts);
                    pl.uses.push_back({ec_id, bound_ori ? oe_ori : !oe_ori});
                }
                if (!pl.uses.empty())
                    loops.push_back(std::move(pl));
            }

            if (loops.empty())
                continue;

            // Put FACE_OUTER_BOUND first; if no bound is explicitly marked outer,
            // put the loop with the largest 3D bounding-box diagonal first (matching smlibpy _outer_first).
            const bool any_outer = std::any_of(loops.begin(), loops.end(),
                                               [](const ParsedLoop& l) { return l.is_outer; });
            if (any_outer)
            {
                std::stable_sort(loops.begin(), loops.end(),
                                 [](const ParsedLoop& a, const ParsedLoop& b) {
                                     return a.is_outer && !b.is_outer;
                                 });
            }
            else if (loops.size() >= 2)
            {
                auto loop_extent = [&](const ParsedLoop& pl) -> double {
                    if (pl.is_vertex_loop || pl.uses.empty())
                        return -1.0;
                    std::vector<SmPoint3d> lpts;
                    for (const auto& u : pl.uses)
                    {
                        const auto it = made.edge_specs.find(u.ec_id);
                        if (it == made.edge_specs.end())
                            continue;
                        lpts.push_back(it->second.p0);
                        lpts.push_back(it->second.p1);
                        CollectEdgeSamplePoints(it->second, lpts);
                    }
                    if (lpts.empty())
                        return -1.0;
                    SmPoint3d lo = lpts[0], hi = lpts[0];
                    for (const SmPoint3d& p : lpts)
                    {
                        lo.x = std::min(lo.x, p.x); hi.x = std::max(hi.x, p.x);
                        lo.y = std::min(lo.y, p.y); hi.y = std::max(hi.y, p.y);
                        lo.z = std::min(lo.z, p.z); hi.z = std::max(hi.z, p.z);
                    }
                    return (hi - lo).Length();
                };
                std::vector<std::pair<double, size_t>> order;
                order.reserve(loops.size());
                for (size_t i = 0; i < loops.size(); ++i)
                    order.emplace_back(loop_extent(loops[i]), i);
                std::stable_sort(order.begin(), order.end(),
                                 [](const auto& a, const auto& b) { return a.first > b.first; });
                std::vector<ParsedLoop> sorted_loops;
                sorted_loops.reserve(loops.size());
                for (const auto& [ext, idx] : order)
                    sorted_loops.push_back(std::move(loops[idx]));
                loops = std::move(sorted_loops);
            }

            // Join loops that share a vertex (ported from solidcraft assembly/touching.rs)
            JoinTouchingLoops(loops, made);

            // Synthesize missing seam edge for full-circle periodic faces, or locate existing seam
            bool has_forced_z = false, has_forced_x = false, has_forced_v = false;
            bool allow_gap_seam = true;
            SmVector3d forced_z, forced_x;
            double forced_v = 0.0;
            if (TryAddPeriodicSeam(srf_id, face_same_sense, loops, made, forced_z, forced_x))
            {
                has_forced_z = true;
                has_forced_x = true;
            }
            else if (HasSeamLoop(loops))
            {
                allow_gap_seam = false;
                if (const auto* s_ent = model.Find(srf_id))
                {
                    const auto* s_rec = s_ent->FindRecord("CYLINDRICAL_SURFACE");
                    if (!s_rec) s_rec = s_ent->FindRecord("CONICAL_SURFACE");
                    if (!s_rec) s_rec = s_ent->FindRecord("SPHERICAL_SURFACE");
                    const auto* tor_rec = s_ent->FindRecord("TOROIDAL_SURFACE");
                    if (!s_rec) s_rec = tor_rec;
                    int64_t pl_id = 0;
                    SmAxis2Placement s_pl;
                    if (s_rec && p21::GetRef(s_rec->params, 1, pl_id) && ReadAxis2Placement3d(pl_id, s_pl))
                    {
                        if (FindSeamEdgeDirection(loops, made, s_pl.GetOrigin(), s_pl.GetZAxis(), forced_x))
                            has_forced_x = true;
                        double r_maj = 0.0;
                        if (tor_rec && p21::GetDouble(tor_rec->params, 2, r_maj))
                        {
                            if (FindTorusTubeSeam(loops, made, s_pl.GetOrigin(), s_pl.GetZAxis(),
                                                  r_maj * length_scale, forced_v))
                                has_forced_v = true;
                        }
                    }
                    else if (const auto* rev_rec = s_ent->FindRecord("SURFACE_OF_REVOLUTION"))
                    {
                        int64_t ax_id = 0, pt_id = 0, dir_id = 0;
                        if (p21::GetRef(rev_rec->params, 2, ax_id))
                        {
                            const auto* ax_ent = model.Find(ax_id);
                            const auto* ax_rec = ax_ent ? ax_ent->FindRecord("AXIS1_PLACEMENT") : nullptr;
                            SmPoint3d ax_pt;
                            SmVector3d ax_dir(0.0, 0.0, 1.0);
                            if (ax_rec && p21::GetRef(ax_rec->params, 1, pt_id) && ReadPoint(pt_id, ax_pt))
                            {
                                if (p21::GetRef(ax_rec->params, 2, dir_id))
                                    ReadDirection(dir_id, ax_dir);
                                ax_dir.Unitize();
                                if (FindSeamEdgeDirection(loops, made, ax_pt, ax_dir, forced_x))
                                    has_forced_x = true;
                            }
                        }
                    }
                }
            }

            // Ensure a loop containing a seam edge (same edge used twice) is the outer loop (index 0),
            // because SMLib treats loops[0] as the outer loop (IsOuterLoop()).
            auto has_seam_edge = [](const ParsedLoop& pl) {
                if (pl.is_vertex_loop) return false;
                for (size_t i = 0; i < pl.uses.size(); ++i)
                    for (size_t j = i + 1; j < pl.uses.size(); ++j)
                        if (pl.uses[i].ec_id == pl.uses[j].ec_id) return true;
                return false;
            };
            if (!loops.empty() && !has_seam_edge(loops[0]))
            {
                for (size_t i = 1; i < loops.size(); ++i)
                {
                    if (has_seam_edge(loops[i]))
                    {
                        std::rotate(loops.begin(), loops.begin() + static_cast<ptrdiff_t>(i),
                                    loops.begin() + static_cast<ptrdiff_t>(i + 1));
                        break;
                    }
                }
            }

            const bool want_same_sense = (face_same_sense != reversed_shell);
            const bool need_open_flip = (!is_closed_solid && !want_same_sense);
            bool flipped_in_place = false;
            SmSurface* srf = BuildSurface(srf_id, face_pts, need_open_flip, &flipped_in_place,
                                          has_forced_z ? &forced_z : nullptr,
                                          has_forced_x ? &forced_x : nullptr,
                                          has_forced_v ? &forced_v : nullptr,
                                          allow_gap_seam);
            if (!srf)
            {
                warnings.push_back("Face #" + std::to_string(fref.ref) + ": unsupported surface");
                continue;
            }

            // SMLib's SmTess::OutputFacePolygons always winds open-shell faces along the
            // natural surface normal (+N) because both faceuses live in the infinite void
            // region (IsVoid()==TRUE). Flipping the surface parameterization in-place makes
            // +N match the STEP face normal natively for tessellation, queries, and re-export.
            if (need_open_flip && !flipped_in_place && srf->GetType() == SmBSplineSurface_TYPE)
            {
                if (static_cast<SmBSplineSurface*>(srf)->Reverse(SM_SP_U) == SM_SUCCESS)
                    flipped_in_place = true;
            }

            const bool eff_face_same_sense = flipped_in_place ? !face_same_sense : face_same_sense;
            const SmOrientType face_ori =
                (eff_face_same_sense != reversed_shell) ? SM_OT_SAME : SM_OT_OPPOSITE;
            if (!bc.StartFace(face_ori))
            {
                delete srf;
                warnings.push_back("Face #" + std::to_string(fref.ref) + ": StartFace failed");
                continue;
            }
            if (bc.SetFaceSurface(srf, srf->GetNaturalUVDomain()) != SM_SUCCESS)
            {
                delete srf;
                bc.EndFace();
                warnings.push_back("Face #" + std::to_string(fref.ref) + ": SetFaceSurface failed");
                continue;
            }

            for (const ParsedLoop& pl : loops)
            {
                if (pl.is_vertex_loop)
                {
                    bc.StartAndEndSingleVertexLoop(pl.vertex_pt);
                    continue;
                }

                // Loops run CCW around the face normal (STEP convention)
                const SmOrientType loop_ori = eff_face_same_sense ? SM_OT_SAME : SM_OT_OPPOSITE;
                if (!bc.StartLoop(loop_ori))
                    continue;

                std::vector<std::pair<SmEdge*, int64_t>> fresh;
                for (const LoopEdgeUse& use : pl.uses)
                {
                    const SmOrientType eo = use.forward ? SM_OT_SAME : SM_OT_OPPOSITE;
                    const auto it_edge = made.edges.find(use.ec_id);
                    if (it_edge != made.edges.end())
                    {
                        if (bc.StartEdge(eo, it_edge->second, nullptr, nullptr))
                            bc.EndEdge();
                        continue;
                    }

                    const EdgeSpec& spec = made.edge_specs.at(use.ec_id);
                    SmCurve* crv = nullptr;
                    if (auto it_syn = made.synthetic_curves.find(spec.curve_id);
                        it_syn != made.synthetic_curves.end())
                    {
                        crv = it_syn->second;
                        made.synthetic_curves.erase(it_syn);
                    }
                    else
                    {
                        crv = BuildEdgeCurve(spec.curve_id, spec.p0, spec.p1,
                                             spec.v0_id == spec.v1_id, spec.same_sense);
                    }
                    if (!crv)
                    {
                        warnings.push_back("Edge #" + std::to_string(use.ec_id) +
                                           ": unsupported or degenerate edge curve");
                        continue;
                    }

                    SmEdge* e = bc.StartEdge(eo, nullptr,
                                             made.FindVertex(spec.v0_id),
                                             made.FindVertex(spec.v1_id));
                    if (!e)
                    {
                        delete crv;
                        continue;
                    }
                    bc.SetEdgeCurve(crv, FALSE);
                    const SmExtent1d ivl = crv->GetNaturalInterval();
                    bc.SetLimits(SmVertexNode(ivl.GetMin()), SmVertexNode(ivl.GetMax()));
                    bc.EndEdge();

                    made.edges[use.ec_id] = e;
                    made.edge_order.push_back(use.ec_id);
                    fresh.emplace_back(e, use.ec_id);
                }
                bc.EndLoop();

                // Record newly created vertices so subsequent loops reuse them
                for (const auto& [e, ec_id] : fresh)
                {
                    const EdgeSpec& spec = made.edge_specs.at(ec_id);
                    if (SmVertex* v0 = e->GetStartVertex())
                        made.vertices.emplace(spec.v0_id, v0);
                    if (SmVertex* v1 = e->GetEndVertex())
                        made.vertices.emplace(spec.v1_id, v1);
                }
            }

            bc.EndFace();
            appearance_out.face_colors.push_back(LookupColor(fref.ref));
            appearance_out.face_names.push_back(GetEntityName(fref.ref));
            appearance_out.face_flipped.push_back((need_open_flip && !flipped_in_place) ? 1 : 0);
            ++faces_added;
        }
    }

    static void GlueFileVertices(SmBrep* brep, const MadeTopo& made)
    {
        std::unordered_map<int64_t, SmVertex*> first;
        for (int64_t ec_id : made.edge_order)
        {
            const auto it_e = made.edges.find(ec_id);
            const auto it_s = made.edge_specs.find(ec_id);
            if (it_e == made.edges.end() || it_s == made.edge_specs.end())
                continue;
            const SmEdge* e = it_e->second;
            const EdgeSpec& spec = it_s->second;
            const std::pair<int64_t, SmVertex*> ends[2] = {
                {spec.v0_id, e->GetStartVertex()},
                {spec.v1_id, e->GetEndVertex()}
            };
            for (const auto& [v_id, have] : ends)
            {
                if (!have)
                    continue;
                auto [it, fresh] = first.emplace(v_id, have);
                SmVertex* want = it->second;
                if (fresh || want == have)
                    continue;
                if (brep->GlueVertices(want, have) == SM_SUCCESS)
                {
                    for (auto& kv : first)
                    {
                        if (kv.second == have)
                            kv.second = want;
                    }
                }
            }
        }
    }

    static void TightenUVDomains(SmBrep* brep)
    {
        SmTArray<SmFace*> faces;
        brep->GetFaces(faces);
        for (ULONG i = 0; i < faces.GetSize(); ++i)
        {
            SmExtent2d dom;
            if (faces[i]->CalculateUVDomainFromUVTrimCurves(dom, TRUE) != SM_SUCCESS)
                continue;
            const SmExtent2d whole = faces[i]->GetUVDomain();
            const double du = dom.GetUInterval().GetLength();
            const double dv = dom.GetVInterval().GetLength();
            if (!(std::isfinite(du) && std::isfinite(dv) && du > 0.0 && dv > 0.0))
                continue;
            const bool nu = du < 0.5 * whole.GetUInterval().GetLength();
            const bool nv = dv < 0.5 * whole.GetVInterval().GetLength();
            if (nu || nv)
            {
                faces[i]->SetUVDomain(SmExtent2d(
                    nu ? dom.GetUMin() : whole.GetUMin(),
                    nv ? dom.GetVMin() : whole.GetVMin(),
                    nu ? dom.GetUMax() : whole.GetUMax(),
                    nv ? dom.GetVMax() : whole.GetVMax()));
            }
        }
    }

    SmBrep* BuildBrepFromShell(int64_t shell_id,
                               bool is_closed_solid,
                               int64_t owner_entity_id,
                               const std::vector<int64_t>& void_shell_ids,
                               BodyAppearance& appearance_out)
    {
        appearance_out = BodyAppearance{};
        int64_t sm_id = 0;
        if (const auto it_sm = shell_to_surface_model.find(shell_id); it_sm != shell_to_surface_model.end())
            sm_id = it_sm->second;

        if (owner_entity_id > 0)
            appearance_out.color = LookupColor(owner_entity_id);
        if (!appearance_out.color.valid && sm_id > 0)
            appearance_out.color = LookupColor(sm_id);
        if (!appearance_out.color.valid)
            appearance_out.color = LookupColor(shell_id);

        if (owner_entity_id > 0)
            appearance_out.product_name = LookupProductName(owner_entity_id);
        if (appearance_out.product_name.empty() && sm_id > 0)
            appearance_out.product_name = LookupProductName(sm_id);
        if (appearance_out.product_name.empty())
            appearance_out.product_name = LookupProductName(shell_id);

        appearance_out.name = GetEntityName(owner_entity_id);
        if (appearance_out.name.empty() && sm_id > 0)
            appearance_out.name = GetEntityName(sm_id);
        if (appearance_out.name.empty())
            appearance_out.name = GetEntityName(shell_id);
        if (appearance_out.name.empty())
            appearance_out.name = appearance_out.product_name;

        SmBrepConstructor bc;
        SmBrep* brep = bc.StartBrep(ctx);
        if (!brep)
            return nullptr;

        MadeTopo made;
        size_t total_faces = 0;

        SmRegion* region = nullptr;
        if (is_closed_solid)
        {
            region = bc.StartRegion(TRUE, nullptr);
            if (!region)
            {
                delete brep;
                return nullptr;
            }
        }

        SmShell *outer = nullptr, *inner = nullptr;
        if (bc.StartShell(outer, inner) != SM_SUCCESS)
        {
            delete brep;
            return nullptr;
        }

        AddShellFaces(bc, shell_id, is_closed_solid, false, made, appearance_out, total_faces);

        if (total_faces == 0 || bc.EndShell(FALSE) != SM_SUCCESS)
        {
            delete brep;
            return nullptr;
        }
        if (is_closed_solid && bc.EndRegion() != SM_SUCCESS)
        {
            delete brep;
            return nullptr;
        }

        // Optional void cavities (BREP_WITH_VOIDS)
        if (is_closed_solid && region)
        {
            for (int64_t void_shell_id : void_shell_ids)
            {
                SmRegion* cavity = bc.StartRegion(TRUE, region);
                if (!cavity)
                    continue;
                SmShell *v_outer = nullptr, *v_inner = nullptr;
                if (bc.StartShell(v_outer, v_inner) != SM_SUCCESS)
                    continue;
                size_t void_faces = 0;
                AddShellFaces(bc, void_shell_id, true, false, made, appearance_out, void_faces);
                bc.EndShell(FALSE);
                bc.EndRegion();
                cavity->SetIsVoid(TRUE);
            }
        }

        if (bc.EndBrep() != SM_SUCCESS)
        {
            delete brep;
            warnings.push_back("Shell #" + std::to_string(shell_id) +
                               ": SmBrepConstructor::EndBrep failed");
            return nullptr;
        }

        GlueFileVertices(brep, made);

        if (opts.rebuild_uv_trim_curves)
        {
            SmTrimmingTools::CreateUVTrimCurves(brep);
        }
        TightenUVDomains(brep);

        // Only run SmApiHealBrep eagerly on closed solids: on open shells (e.g. SamplePanel.stp),
        // SMLib's healer can collapse/corrupt valid trimmed B-spline faces.
        if (opts.heal && is_closed_solid)
        {
            SmApiHealBrep(brep);
        }

        return brep;
    }

    // ---- Free wireframes, curves, and points ----

    bool ExtractTrimSelection(const p21::Value& trim_list,
                              bool& has_pt,
                              SmPoint3d& pt,
                              bool& has_param,
                              double& param) const
    {
        has_pt = false;
        has_param = false;
        if (!trim_list.IsList())
            return false;
        for (const auto& item : trim_list.list)
        {
            if (item.IsRef())
            {
                if (ReadPoint(item.ref, pt) || ReadVertexPoint(item.ref, pt))
                    has_pt = true;
            }
            else if (item.kind == p21::ValueKind::Typed && item.text == "PARAMETER_VALUE" &&
                     !item.list.empty() && item.list[0].kind == p21::ValueKind::Num)
            {
                param = item.list[0].num;
                has_param = true;
            }
        }
        return has_pt || has_param;
    }

    void EmitFreeItem(int64_t elem_id,
                      const std::string& prod_name,
                      const std::string& group_name,
                      const Color& inherited_color,
                      std::unordered_set<int64_t>& visited,
                      std::vector<FreeCurve>& out_curves,
                      std::vector<FreePoint>& out_points)
    {
        if (elem_id <= 0 || !visited.insert(elem_id).second)
            return;
        const auto* ent = model.Find(elem_id);
        if (!ent)
            return;

        if (ent->HasRecord("AXIS2_PLACEMENT_3D") || ent->HasRecord("AXIS2_PLACEMENT_2D"))
            return;

        Color col = LookupColor(elem_id);
        if (!col.valid)
            col = inherited_color;

        auto pick_name = [&](int64_t id) -> std::string {
            std::string n = GetEntityName(id);
            if (n.empty())
                n = group_name;
            if (n.empty())
                n = prod_name;
            return n;
        };

        // Free point: CARTESIAN_POINT or VERTEX_POINT
        if (ent->HasRecord("CARTESIAN_POINT") || ent->HasRecord("VERTEX_POINT"))
        {
            SmPoint3d pt;
            if (ReadPoint(elem_id, pt) || ReadVertexPoint(elem_id, pt))
            {
                FreePoint fp;
                fp.name = pick_name(elem_id);
                fp.product_name = prod_name;
                fp.position = {pt.x, pt.y, pt.z};
                fp.color = col;
                out_points.push_back(std::move(fp));
            }
            return;
        }

        // EDGE_CURVE (used by EDGE_BASED_WIREFRAME_MODEL -> CONNECTED_EDGE_SET)
        if (ent->HasRecord("EDGE_CURVE"))
        {
            EdgeSpec spec;
            if (!ReadEdgeSpec(elem_id, spec))
                return;
            if (!col.valid)
                col = LookupColor(spec.curve_id);
            const bool is_closed = (spec.v0_id == spec.v1_id);
            SmCurve* crv = BuildEdgeCurve(spec.curve_id, spec.p0, spec.p1, is_closed, spec.same_sense);
            if (!crv)
                return;
            FreeCurve fc;
            fc.name = pick_name(elem_id);
            fc.product_name = prod_name;
            fc.group_name = !group_name.empty() ? group_name : prod_name;
            fc.curve = crv;
            fc.color = col;
            out_curves.push_back(std::move(fc));
            return;
        }

        // COMPOSITE_CURVE -> expand each COMPOSITE_CURVE_SEGMENT
        if (const auto* cc = ent->FindRecord("COMPOSITE_CURVE"))
        {
            std::string cc_name = GetEntityName(elem_id);
            if (cc_name.empty())
                cc_name = group_name;
            if (const auto* segs = p21::GetList(cc->params, 1))
            {
                for (const auto& sref : *segs)
                {
                    if (!sref.IsRef())
                        continue;
                    const auto* sent = model.Find(sref.ref);
                    if (!sent)
                        continue;
                    const auto* srec = sent->FindRecord("COMPOSITE_CURVE_SEGMENT");
                    int64_t parent_id = 0;
                    if (srec && p21::GetRef(srec->params, 2, parent_id))
                    {
                        EmitFreeItem(parent_id, prod_name, cc_name, col, visited, out_curves, out_points);
                    }
                }
            }
            return;
        }

        // TRIMMED_CURVE
        if (const auto* tc = ent->FindRecord("TRIMMED_CURVE"))
        {
            int64_t basis_id = 0;
            if (!p21::GetRef(tc->params, 1, basis_id) || tc->params.size() < 5)
                return;
            bool sense = true;
            p21::GetBool(tc->params, 4, sense);
            bool has_p0 = false, has_t0 = false, has_p1 = false, has_t1 = false;
            SmPoint3d p0, p1;
            double t0 = 0.0, t1 = 0.0;
            ExtractTrimSelection(tc->params[2], has_p0, p0, has_t0, t0);
            ExtractTrimSelection(tc->params[3], has_p1, p1, has_t1, t1);

            if (!col.valid)
                col = LookupColor(basis_id);

            auto eval_trim_param = [&](int64_t cid, double t, SmPoint3d& out_pt) -> bool {
                cid = UnwrapCurveId(cid);
                const auto* cent = model.Find(cid);
                if (!cent)
                    return false;
                if (const auto* crec = cent->FindRecord("CIRCLE"))
                {
                    int64_t pl_id = 0;
                    double r = 0.0;
                    SmAxis2Placement pl;
                    if (!p21::GetRef(crec->params, 1, pl_id) ||
                        !p21::GetDouble(crec->params, 2, r) ||
                        !ReadAxis2Placement3d(pl_id, pl))
                        return false;
                    const double rad = t * model.units.angle_to_rad;
                    const double rs = r * length_scale;
                    out_pt = pl.GetOrigin() + pl.GetXAxis() * (rs * std::cos(rad)) +
                             pl.GetYAxis() * (rs * std::sin(rad));
                    return true;
                }
                if (const auto* erec = cent->FindRecord("ELLIPSE"))
                {
                    int64_t pl_id = 0;
                    double r1 = 0.0, r2 = 0.0;
                    SmAxis2Placement pl;
                    if (!p21::GetRef(erec->params, 1, pl_id) ||
                        !p21::GetDouble(erec->params, 2, r1) ||
                        !p21::GetDouble(erec->params, 3, r2) ||
                        !ReadAxis2Placement3d(pl_id, pl))
                        return false;
                    const double rad = t * model.units.angle_to_rad;
                    out_pt = pl.GetOrigin() + pl.GetXAxis() * (r1 * length_scale * std::cos(rad)) +
                             pl.GetYAxis() * (r2 * length_scale * std::sin(rad));
                    return true;
                }
                if (const auto* lrec = cent->FindRecord("LINE"))
                {
                    int64_t pt_id = 0, vec_id = 0;
                    SmPoint3d o;
                    SmVector3d d;
                    double mag = 1.0;
                    if (!p21::GetRef(lrec->params, 1, pt_id) ||
                        !p21::GetRef(lrec->params, 2, vec_id) ||
                        !ReadPoint(pt_id, o) ||
                        !ReadVector(vec_id, d, mag))
                        return false;
                    out_pt = o + d * (t * mag);
                    return true;
                }
                return false;
            };

            if (!has_p0 && has_t0)
                has_p0 = eval_trim_param(basis_id, t0, p0);
            if (!has_p1 && has_t1)
                has_p1 = eval_trim_param(basis_id, t1, p1);

            SmCurve* crv = nullptr;
            if (has_p0 && has_p1)
            {
                const bool is_closed = ((p1 - p0).Length() < 1e-6);
                crv = BuildEdgeCurve(basis_id, p0, p1, is_closed, sense);
            }
            else if (has_t0 && has_t1)
            {
                SmCurve* base = BuildCurve(basis_id);
                if (base)
                {
                    SmPoint3d ep0, ep1;
                    if (base->EvaluatePoint(t0, ep0) == SM_SUCCESS &&
                        base->EvaluatePoint(t1, ep1) == SM_SUCCESS)
                    {
                        delete base;
                        const bool is_closed = ((ep1 - ep0).Length() < 1e-6);
                        crv = BuildEdgeCurve(basis_id, ep0, ep1, is_closed, sense);
                    }
                    else
                    {
                        crv = base;
                    }
                }
            }
            else
            {
                crv = BuildCurve(basis_id);
            }

            if (crv)
            {
                FreeCurve fc;
                fc.name = pick_name(elem_id);
                fc.product_name = prod_name;
                fc.group_name = !group_name.empty() ? group_name : prod_name;
                fc.curve = crv;
                fc.color = col;
                out_curves.push_back(std::move(fc));
            }
            return;
        }

        // POLYLINE -> sequence of SmLine segments
        if (const auto* pl = ent->FindRecord("POLYLINE"))
        {
            const auto* pts = p21::GetList(pl->params, 1);
            if (!pts || pts->size() < 2)
                return;
            std::vector<SmPoint3d> poly;
            poly.reserve(pts->size());
            for (const auto& pr : *pts)
            {
                SmPoint3d p;
                if (pr.IsRef() && ReadPoint(pr.ref, p))
                    poly.push_back(p);
            }
            const std::string nm = pick_name(elem_id);
            const std::string grp = !group_name.empty() ? group_name : prod_name;
            for (size_t i = 0; i + 1 < poly.size(); ++i)
            {
                if ((poly[i + 1] - poly[i]).Length() < 1e-12)
                    continue;
                SmLine* seg = nullptr;
                if (SmLine::CreateLineSegment(ctx, 3, poly[i], poly[i + 1], seg, nullptr) == SM_SUCCESS && seg)
                {
                    FreeCurve fc;
                    fc.name = nm;
                    fc.product_name = prod_name;
                    fc.group_name = grp;
                    fc.curve = seg;
                    fc.color = col;
                    out_curves.push_back(std::move(fc));
                }
            }
            return;
        }

        // Standalone finite curve (CIRCLE, ELLIPSE, B_SPLINE_CURVE, B_SPLINE_CURVE_WITH_KNOTS)
        if (ent->HasRecord("CIRCLE") || ent->HasRecord("ELLIPSE") ||
            ent->HasRecord("B_SPLINE_CURVE") || ent->HasRecord("B_SPLINE_CURVE_WITH_KNOTS"))
        {
            if (SmCurve* crv = BuildCurve(elem_id))
            {
                FreeCurve fc;
                fc.name = pick_name(elem_id);
                fc.product_name = prod_name;
                fc.group_name = !group_name.empty() ? group_name : prod_name;
                fc.curve = crv;
                fc.color = col;
                out_curves.push_back(std::move(fc));
            }
        }
    }

    void ExtractFreeWireframesAndPoints(std::vector<FreeCurve>& out_curves,
                                        std::vector<FreePoint>& out_points)
    {
        std::unordered_set<int64_t> visited_items;
        std::unordered_set<int64_t> consumed_sets;

        // 1. EDGE_BASED_WIREFRAME_MODEL -> CONNECTED_EDGE_SET -> EDGE_CURVE
        for (int64_t id : model.entity_order)
        {
            const auto* ent = model.Find(id);
            if (!ent)
                continue;
            const auto* wf = ent->FindRecord("EDGE_BASED_WIREFRAME_MODEL");
            if (!wf)
                continue;
            consumed_sets.insert(id);
            const std::string prod_name = LookupProductName(id);
            const std::string model_name = GetEntityName(id);
            const Color model_col = LookupColor(id);
            const auto* sets = p21::GetList(wf->params, 1);
            if (!sets)
                continue;
            for (const auto& sref : *sets)
            {
                if (!sref.IsRef())
                    continue;
                consumed_sets.insert(sref.ref);
                const auto* sent = model.Find(sref.ref);
                if (!sent)
                    continue;
                const auto* ces = sent->FindRecord("CONNECTED_EDGE_SET");
                if (!ces)
                    continue;
                std::string grp = GetEntityName(sref.ref);
                if (grp.empty())
                    grp = !model_name.empty() ? model_name : prod_name;
                Color set_col = LookupColor(sref.ref);
                if (!set_col.valid)
                    set_col = model_col;
                if (const auto* edges = p21::GetList(ces->params, 1))
                {
                    for (const auto& eref : *edges)
                    {
                        if (eref.IsRef())
                            EmitFreeItem(eref.ref, prod_name, grp, set_col,
                                         visited_items, out_curves, out_points);
                    }
                }
            }
        }

        // 2. Standalone CONNECTED_EDGE_SET not already consumed by EDGE_BASED_WIREFRAME_MODEL
        for (int64_t id : model.entity_order)
        {
            if (consumed_sets.count(id))
                continue;
            const auto* ent = model.Find(id);
            if (!ent)
                continue;
            const auto* ces = ent->FindRecord("CONNECTED_EDGE_SET");
            if (!ces)
                continue;
            consumed_sets.insert(id);
            const std::string prod_name = LookupProductName(id);
            std::string grp = GetEntityName(id);
            if (grp.empty())
                grp = prod_name;
            const Color set_col = LookupColor(id);
            if (const auto* edges = p21::GetList(ces->params, 1))
            {
                for (const auto& eref : *edges)
                {
                    if (eref.IsRef())
                        EmitFreeItem(eref.ref, prod_name, grp, set_col,
                                     visited_items, out_curves, out_points);
                }
            }
        }

        // 3. GEOMETRIC_CURVE_SET and GEOMETRIC_SET (free curves & free points)
        for (int64_t id : model.entity_order)
        {
            const auto* ent = model.Find(id);
            if (!ent)
                continue;
            const auto* rec = ent->FindRecord("GEOMETRIC_CURVE_SET");
            if (!rec)
                rec = ent->FindRecord("GEOMETRIC_SET");
            if (!rec)
                continue;
            consumed_sets.insert(id);
            const std::string prod_name = LookupProductName(id);
            std::string grp = GetEntityName(id);
            if (grp.empty())
                grp = prod_name;
            const Color set_col = LookupColor(id);
            if (const auto* elems = p21::GetList(rec->params, 1))
            {
                for (const auto& eref : *elems)
                {
                    if (eref.IsRef())
                        EmitFreeItem(eref.ref, prod_name, grp, set_col,
                                     visited_items, out_curves, out_points);
                }
            }
        }

        // 4. Direct items in wireframe / surface / generic shape representations
        for (int64_t id : model.entity_order)
        {
            const auto* ent = model.Find(id);
            if (!ent)
                continue;
            for (const auto& rec : ent->records)
            {
                if (rec.type != "GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION" &&
                    rec.type != "EDGE_BASED_WIREFRAME_SHAPE_REPRESENTATION" &&
                    rec.type != "GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION")
                    continue;
                const auto* items = p21::GetList(rec.params, 1);
                if (!items)
                    continue;
                std::string prod_name;
                if (const auto it = rep_to_product_name.find(id); it != rep_to_product_name.end())
                    prod_name = it->second;
                std::string grp = GetEntityName(id);
                if (grp.empty())
                    grp = prod_name;
                for (const auto& iref : *items)
                {
                    if (!iref.IsRef() || consumed_sets.count(iref.ref))
                        continue;
                    EmitFreeItem(iref.ref, prod_name, grp, Color{},
                                 visited_items, out_curves, out_points);
                }
            }
        }
    }
};

} // namespace

ImportResult ReadStepString(std::string_view content,
                            const ImportOptions& opts,
                            SmContext* context)
{
    ImportResult result;
    SmContext* ctx = context ? context : SmApiGetOrCreateContext();
    if (!ctx)
    {
        result.error = "Failed to acquire SmContext";
        return result;
    }

    std::string parse_err;
    const p21::Model model = p21::Parse(content, &parse_err);
    if (!parse_err.empty())
    {
        result.error = parse_err;
        return result;
    }
    result.entity_count = model.entities.size();
    if (!model.dropped.empty())
    {
        result.warnings.push_back("Dropped " + std::to_string(model.dropped.size()) +
                                  " malformed entities during parse");
    }

    StepImporter importer(model, opts, *ctx);
    std::unordered_set<int64_t> consumed_shells;

    // 1. MANIFOLD_SOLID_BREP & BREP_WITH_VOIDS
    for (int64_t id : model.entity_order)
    {
        const auto* ent = model.Find(id);
        if (!ent)
            continue;
        if (const auto* rec = ent->FindRecord("MANIFOLD_SOLID_BREP"))
        {
            int64_t shell_id = 0;
            if (p21::GetRef(rec->params, 1, shell_id))
            {
                consumed_shells.insert(shell_id);
                BodyAppearance app;
                if (SmBrep* b = importer.BuildBrepFromShell(shell_id, true, id, {}, app))
                {
                    result.breps.push_back(b);
                    result.appearances.push_back(std::move(app));
                    ++result.solid_count;
                }
            }
        }
        else if (const auto* rec = ent->FindRecord("BREP_WITH_VOIDS"))
        {
            int64_t shell_id = 0;
            if (p21::GetRef(rec->params, 1, shell_id))
            {
                consumed_shells.insert(shell_id);
                std::vector<int64_t> void_shells;
                if (const auto* voids = p21::GetList(rec->params, 2))
                {
                    for (const auto& vr : *voids)
                    {
                        if (!vr.IsRef())
                            continue;
                        const auto* vent = model.Find(vr.ref);
                        if (!vent)
                            continue;
                        if (const auto* osh = vent->FindRecord("ORIENTED_CLOSED_SHELL"))
                        {
                            int64_t vs_id = 0;
                            if (p21::GetRef(osh->params, 3, vs_id))
                            {
                                consumed_shells.insert(vs_id);
                                void_shells.push_back(vs_id);
                            }
                        }
                        else if (vent->HasRecord("CLOSED_SHELL"))
                        {
                            consumed_shells.insert(vr.ref);
                            void_shells.push_back(vr.ref);
                        }
                    }
                }
                BodyAppearance app;
                if (SmBrep* b = importer.BuildBrepFromShell(shell_id, true, id, void_shells, app))
                {
                    result.breps.push_back(b);
                    result.appearances.push_back(std::move(app));
                    ++result.solid_count;
                }
            }
        }
    }

    // 2. Standalone CLOSED_SHELL / OPEN_SHELL not referenced by any solid
    for (int64_t id : model.entity_order)
    {
        if (consumed_shells.count(id))
            continue;
        const auto* ent = model.Find(id);
        if (!ent)
            continue;
        if (ent->HasRecord("CLOSED_SHELL"))
        {
            BodyAppearance app;
            if (SmBrep* b = importer.BuildBrepFromShell(id, true, 0, {}, app))
            {
                result.breps.push_back(b);
                result.appearances.push_back(std::move(app));
                ++result.shell_count;
            }
        }
        else if (ent->HasRecord("OPEN_SHELL"))
        {
            BodyAppearance app;
            if (SmBrep* b = importer.BuildBrepFromShell(id, false, 0, {}, app))
            {
                result.breps.push_back(b);
                result.appearances.push_back(std::move(app));
                ++result.shell_count;
            }
        }
    }

    // 3. Free wireframes, curves, and points
    importer.ExtractFreeWireframesAndPoints(result.free_curves, result.free_points);

    result.warnings.insert(result.warnings.end(),
                           importer.warnings.begin(),
                           importer.warnings.end());
    result.ok = !result.breps.empty() || !result.free_curves.empty() || !result.free_points.empty();
    if (!result.ok && result.error.empty())
    {
        result.error = "No supported B-Rep solids, shells, curves, or points found in STEP data";
    }
    return result;
}

ImportResult ReadStepFile(const std::filesystem::path& path,
                          const ImportOptions& opts,
                          SmContext* context)
{
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs)
    {
        ImportResult r;
        r.error = "Failed to open STEP file: " + path.string();
        return r;
    }
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return ReadStepString(oss.str(), opts, context);
}

} // namespace smlib_step
