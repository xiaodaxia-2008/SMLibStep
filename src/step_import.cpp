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
#include <SmEllipse.h>
#include <SmLine.h>
#include <SmPlane.h>
#include <SmSphere.h>
#include <SmSurfOfExtrusion.h>
#include <SmSurfOfRevolution.h>
#include <SmSurface.h>
#include <SmTArray.h>
#include <SmTorus.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

namespace smlib_step
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

struct StepImporter
{
    const p21::Model& model;
    const ImportOptions& opts;
    SmContext& ctx;
    double length_scale = 1.0; // file unit -> target unit
    std::vector<std::string> warnings;

    StepImporter(const p21::Model& m, const ImportOptions& o, SmContext& c)
        : model(m), opts(o), ctx(c)
    {
        const double target = (o.target_unit == LengthUnit::Metre) ? 1000.0 : 1.0;
        length_scale = m.units.length_to_mm / target;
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
            // Project opt_x orthogonal to z_out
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

    SmCurve* BuildBSplineCurve(const p21::Entity& ent)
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
            // Complex entity: B_SPLINE_CURVE(degree, cp_list, form, closed, self_int)
            p21::GetInt(bsc->params, 0, degree);
            cp_list = p21::GetList(bsc->params, 1);
            if (knots_rec)
            {
                // Complex: B_SPLINE_CURVE_WITH_KNOTS(mults, knots, knot_spec)
                mult_list = p21::GetList(knots_rec->params, 0);
                knot_list = p21::GetList(knots_rec->params, 1);
            }
        }
        else if (knots_rec)
        {
            // Simple entity: B_SPLINE_CURVE_WITH_KNOTS(name, degree, cp_list, form, closed, self_int, mults, knots, knot_spec)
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
            // Handle UNIFORM_CURVE / QUASI_UNIFORM_CURVE fallback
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

        // Clamp check: end multiplicities must be degree+1 for SmBSplineCurve::CreateCanonical
        if (mults.GetSize() >= 2 &&
            (mults[0] < static_cast<ULONG>(degree + 1) ||
             mults[mults.GetSize() - 1] < static_cast<ULONG>(degree + 1)))
        {
            warnings.push_back("Entity #" + std::to_string(ent.id) +
                               ": unclamped B_SPLINE_CURVE skipped");
            return nullptr;
        }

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

        if (const auto* rec = ent->FindRecord("SURFACE_CURVE"))
        {
            int64_t c3d_id = 0;
            if (p21::GetRef(rec->params, 1, c3d_id))
                return BuildCurve(c3d_id);
        }

        if (const auto* rec = ent->FindRecord("SEAM_CURVE"))
        {
            int64_t c3d_id = 0;
            if (p21::GetRef(rec->params, 1, c3d_id))
                return BuildCurve(c3d_id);
        }

        if (const auto* rec = ent->FindRecord("INTERSECTION_CURVE"))
        {
            int64_t c3d_id = 0;
            if (p21::GetRef(rec->params, 1, c3d_id))
                return BuildCurve(c3d_id);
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

        if (u_mults.GetSize() < 2 || v_mults.GetSize() < 2 ||
            u_mults[0] < static_cast<ULONG>(u_deg + 1) ||
            u_mults[u_mults.GetSize() - 1] < static_cast<ULONG>(u_deg + 1) ||
            v_mults[0] < static_cast<ULONG>(v_deg + 1) ||
            v_mults[v_mults.GetSize() - 1] < static_cast<ULONG>(v_deg + 1))
        {
            warnings.push_back("Entity #" + std::to_string(ent.id) +
                               ": unclamped B_SPLINE_SURFACE skipped");
            return nullptr;
        }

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

    SmSurface* BuildSurface(int64_t id)
    {
        const auto* ent = model.Find(id);
        if (!ent)
            return nullptr;

        if (const auto* rec = ent->FindRecord("PLANE"))
        {
            int64_t pl_id = 0;
            if (!p21::GetRef(rec->params, 1, pl_id))
                return nullptr;
            SmAxis2Placement pl;
            if (!ReadAxis2Placement3d(pl_id, pl))
                return nullptr;
            SmPlane* plane = nullptr;
            const SmStatus st = SmPlane::CreateCanonical(ctx, pl, plane);
            return (st == SM_SUCCESS) ? plane : nullptr;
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
            SmCylinder* cyl = nullptr;
            const SmStatus st = SmCylinder::CreateCanonical(ctx, pl, radius * length_scale, cyl);
            return (st == SM_SUCCESS) ? cyl : nullptr;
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
            double semi_deg = semi_angle * model.units.angle_to_rad * kRadToDeg;
            if (semi_deg < 0.0)
            {
                // SmCone::CreateCanonical requires semi-angle in [0, 90] deg.
                // Flip Z (keep X, negate Y) so the cone opens along -Z.
                pl.SetCanonical(pl.GetOrigin(), pl.GetXAxis(), -pl.GetYAxis());
                semi_deg = -semi_deg;
            }
            SmCone* cone = nullptr;
            const SmStatus st = SmCone::CreateCanonical(
                ctx, pl, radius * length_scale, semi_deg, cone);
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
            SmTorus* tor = nullptr;
            const SmStatus st = SmTorus::CreateCanonical(
                ctx, pl, r_maj * length_scale, r_min * length_scale, tor);
            return (st == SM_SUCCESS) ? tor : nullptr;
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
                delete gen_crv;
                return nullptr;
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
            const auto* v_ent = model.Find(vec_id);
            const auto* v_rec = v_ent ? v_ent->FindRecord("VECTOR") : nullptr;
            if (!v_rec || v_rec->params.size() < 3)
            {
                delete bsc;
                return nullptr;
            }
            int64_t dir_id = 0;
            double mag = 1.0;
            if (!p21::GetRef(v_rec->params, 1, dir_id) || !p21::GetDouble(v_rec->params, 2, mag))
            {
                delete bsc;
                return nullptr;
            }
            SmVector3d dir(0.0, 0.0, 1.0);
            if (!ReadDirection(dir_id, dir))
            {
                delete bsc;
                return nullptr;
            }
            SmSurfOfExtrusion* ext = nullptr;
            const SmStatus st = SmSurfOfExtrusion::CreateCanonical(ctx, bsc, dir * (mag * length_scale), ext);
            if (st != SM_SUCCESS || !ext)
            {
                delete bsc;
                return nullptr;
            }
            return ext;
        }

        return nullptr;
    }

    // ---- Shell -> SmBrep via SmBrepData + MakeTopologyFromData ----

    SmBrep* BuildBrepFromShell(int64_t shell_id, bool is_closed_solid)
    {
        const auto* shell_ent = model.Find(shell_id);
        if (!shell_ent)
            return nullptr;
        const auto* shell_rec = shell_ent->FindRecord("CLOSED_SHELL");
        if (!shell_rec)
            shell_rec = shell_ent->FindRecord("OPEN_SHELL");
        if (!shell_rec)
            return nullptr;

        const auto* face_refs = p21::GetList(shell_rec->params, 1);
        if (!face_refs || face_refs->empty())
            return nullptr;

        SmBrepData* data = new (ctx) SmBrepData(is_closed_solid ? TRUE : FALSE, SM_DS_SMLIB);
        data->m_bIsGeomBorrowed = FALSE;
        data->m_sZoneTol3d = SM_ZONE_TOL_3D;
        data->m_sApproxTol3d = SM_APPROX_TOL_3D;

        std::unordered_map<int64_t, ULONG> vertex_map;
        std::unordered_map<int64_t, ULONG> edge_map;
        std::unordered_map<int64_t, ULONG> curve_map;
        std::unordered_map<int64_t, ULONG> surf_map;

        auto get_or_add_vertex = [&](int64_t vp_id) -> ULONG {
            const auto it = vertex_map.find(vp_id);
            if (it != vertex_map.end())
                return it->second;
            const auto* ent = model.Find(vp_id);
            if (!ent)
                return SM_UNDEF_ULONG;
            const auto* rec = ent->FindRecord("VERTEX_POINT");
            if (!rec)
                return SM_UNDEF_ULONG;
            int64_t pt_id = 0;
            if (!p21::GetRef(rec->params, 1, pt_id))
                return SM_UNDEF_ULONG;
            SmPoint3d pt;
            if (!ReadPoint(pt_id, pt))
                return SM_UNDEF_ULONG;
            SmVertexData vd;
            vd.m_vPoint = pt;
            const ULONG idx = data->m_vVertices.GetSize();
            data->m_vVertices.Add(vd);
            vertex_map[vp_id] = idx;
            return idx;
        };

        auto get_or_add_curve = [&](int64_t c_id) -> ULONG {
            const auto it = curve_map.find(c_id);
            if (it != curve_map.end())
                return it->second;
            SmCurve* crv = BuildCurve(c_id);
            if (!crv)
                return SM_UNDEF_ULONG;
            const ULONG idx = data->m_v3DCurves.GetSize();
            data->m_v3DCurves.Add(crv);
            curve_map[c_id] = idx;
            return idx;
        };

        auto get_or_add_surface = [&](int64_t s_id) -> ULONG {
            const auto it = surf_map.find(s_id);
            if (it != surf_map.end())
                return it->second;
            SmSurface* srf = BuildSurface(s_id);
            if (!srf)
                return SM_UNDEF_ULONG;
            const ULONG idx = data->m_vSurfaces.GetSize();
            data->m_vSurfaces.Add(srf);
            surf_map[s_id] = idx;
            return idx;
        };

        auto get_or_add_edge = [&](int64_t ec_id) -> ULONG {
            const auto it = edge_map.find(ec_id);
            if (it != edge_map.end())
                return it->second;
            const auto* ent = model.Find(ec_id);
            if (!ent)
                return SM_UNDEF_ULONG;
            const auto* rec = ent->FindRecord("EDGE_CURVE");
            if (!rec || rec->params.size() < 5)
                return SM_UNDEF_ULONG;

            int64_t v_start_id = 0, v_end_id = 0, c_id = 0;
            bool same_sense = true;
            if (!p21::GetRef(rec->params, 1, v_start_id) ||
                !p21::GetRef(rec->params, 2, v_end_id) ||
                !p21::GetRef(rec->params, 3, c_id))
                return SM_UNDEF_ULONG;
            p21::GetBool(rec->params, 4, same_sense);

            const ULONG sv = get_or_add_vertex(v_start_id);
            const ULONG ev = get_or_add_vertex(v_end_id);
            const ULONG ci = get_or_add_curve(c_id);
            if (sv == SM_UNDEF_ULONG || ev == SM_UNDEF_ULONG || ci == SM_UNDEF_ULONG)
                return SM_UNDEF_ULONG;

            SmCurve* crv = data->m_v3DCurves[ci];
            const SmPoint3d& p0 = data->m_vVertices[sv].m_vPoint;
            const SmPoint3d& p1 = data->m_vVertices[ev].m_vPoint;

            SmExtent1d interval;
            if (crv->GetType() == SmCircle_TYPE || crv->GetType() == SmEllipse_TYPE)
            {
                if (sv == ev)
                {
                    interval.SetMinMax(0.0, 360.0);
                }
                else
                {
                    auto angle_deg = [&](const SmPoint3d& pt) -> double {
                        SmAxis2Placement ax;
                        if (crv->GetType() == SmCircle_TYPE)
                        {
                            double r = 0.0;
                            static_cast<const SmCircle*>(crv)->GetCanonical(ax, r);
                        }
                        else
                        {
                            double r1 = 0.0, r2 = 0.0;
                            static_cast<const SmEllipse*>(crv)->GetCanonical(ax, r1, r2);
                        }
                        const SmVector3d d = pt - ax.GetOrigin();
                        const double x = d.Dot(ax.GetXAxis());
                        const double y = d.Dot(ax.GetYAxis());
                        double deg = std::atan2(y, x) * kRadToDeg;
                        if (deg < 0.0)
                            deg += 360.0;
                        return deg;
                    };
                    double t0 = angle_deg(p0);
                    double t1 = angle_deg(p1);
                    if (same_sense)
                    {
                        if (t1 <= t0)
                            t1 += 360.0;
                        interval.SetMinMax(t0, t1);
                    }
                    else
                    {
                        if (t0 <= t1)
                            t0 += 360.0;
                        interval.SetMinMax(t1, t0);
                    }
                }
            }
            else if (crv->GetType() == SmLine_TYPE)
            {
                const SmLine* ln = static_cast<const SmLine*>(crv);
                const SmPoint3d orig = ln->GetLinePoint();
                const SmVector3d dir = ln->GetLineVector();
                double t0 = (p0 - orig).Dot(dir);
                double t1 = (p1 - orig).Dot(dir);
                if (t0 > t1)
                    std::swap(t0, t1);
                interval.SetMinMax(t0, t1);
            }
            else
            {
                interval = crv->GetNaturalInterval();
            }

            SmEdgeData ed;
            ed.m_lCurve = ci;
            ed.m_lStartVertex = sv;
            ed.m_lEndVertex = ev;
            ed.m_vInterval = interval;
            const ULONG idx = data->m_vEdges.GetSize();
            data->m_vEdges.Add(ed);
            edge_map[ec_id] = idx;
            return idx;
        };

        // Track radial edgeuses for each SmEdge index
        std::vector<std::vector<ULONG>> edge_eus;

        // First collect faces, loops, and edgeuses
        struct BuiltFace
        {
            ULONG face_idx = SM_UNDEF_ULONG;
            bool same_sense = true;
        };
        std::vector<BuiltFace> built_faces;
        bool all_faces_have_uv = true;

        auto add_uv_line = [&](double u0, double v0, double u1, double v1) -> ULONG {
            SmLine* uv_line = nullptr;
            if (SmLine::CreateLineSegment(ctx, 2, SmPoint3d(u0, v0, 0.0), SmPoint3d(u1, v1, 0.0), uv_line) != SM_SUCCESS ||
                !uv_line)
                return SM_UNDEF_ULONG;
            const ULONG idx = data->m_vUVCurves.GetSize();
            data->m_vUVCurves.Add(uv_line);
            return idx;
        };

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

            const ULONG si = get_or_add_surface(srf_id);
            if (si == SM_UNDEF_ULONG)
            {
                warnings.push_back("Face #" + std::to_string(fref.ref) + ": unsupported surface");
                continue;
            }

            const ULONG loop_start = data->m_vLoops.GetSize();
            ULONG loop_count = 0;

            // Put FACE_OUTER_BOUND first
            std::vector<int64_t> ordered_bounds;
            for (const auto& br : *bounds)
            {
                if (!br.IsRef())
                    continue;
                const auto* be = model.Find(br.ref);
                if (be && be->HasRecord("FACE_OUTER_BOUND"))
                    ordered_bounds.push_back(br.ref);
            }
            for (const auto& br : *bounds)
            {
                if (!br.IsRef())
                    continue;
                const auto* be = model.Find(br.ref);
                if (be && !be->HasRecord("FACE_OUTER_BOUND"))
                    ordered_bounds.push_back(br.ref);
            }

            for (int64_t b_id : ordered_bounds)
            {
                const auto* b_ent = model.Find(b_id);
                if (!b_ent)
                    continue;
                const auto* b_rec = b_ent->FindRecord("FACE_OUTER_BOUND");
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
                const auto* l_rec = l_ent->FindRecord("EDGE_LOOP");
                if (!l_rec)
                    continue;
                const auto* oe_refs = p21::GetList(l_rec->params, 1);
                if (!oe_refs || oe_refs->empty())
                    continue;

                const ULONG loop_idx = data->m_vLoops.GetSize();
                const ULONG eu_start = data->m_vEdgeuses.GetSize();
                ULONG eu_count = 0;

                for (const auto& oer : *oe_refs)
                {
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

                    const ULONG ei = get_or_add_edge(ec_id);
                    if (ei == SM_UNDEF_ULONG)
                        continue;

                    if (edge_eus.size() <= ei)
                        edge_eus.resize(ei + 1);

                    SmEUData eud;
                    eud.m_lEUType = 0; // face edge
                    eud.m_lEdge = ei;
                    eud.m_lLoop = loop_idx;
                    eud.m_bOrientation = (oe_ori == bound_ori) ? TRUE : FALSE;
                    eud.m_lUVCurve = SM_UNDEF_ULONG;

                    const ULONG eu_idx = data->m_vEdgeuses.GetSize();
                    data->m_vEdgeuses.Add(eud);
                    edge_eus[ei].push_back(eu_idx);
                    ++eu_count;
                }

                if (eu_count > 0)
                {
                    SmLoopData ld;
                    ld.m_lLoopType = 0;
                    ld.m_lStartEU = eu_start;
                    ld.m_lNumEU = eu_count;
                    data->m_vLoops.Add(ld);
                    ++loop_count;
                }
            }

            if (loop_count == 0)
                continue;

            SmSurface* surf = data->m_vSurfaces[si];
            const SmExtent2d uv_dom = surf->GetNaturalUVDomain();
            const double u_min = uv_dom.GetUMin();
            const double u_max = uv_dom.GetUMax();
            const double v_min = uv_dom.GetVMin();
            const double v_max = uv_dom.GetVMax();

            bool face_has_uv = false;
            SmBoolean rect_trim = UNSURE;

            if (loop_count == 1)
            {
                const SmLoopData& ld = data->m_vLoops[loop_start];
                if (dynamic_cast<SmSphere*>(surf) != nullptr && ld.m_lNumEU == 2)
                {
                    SmEUData& eu0 = data->m_vEdgeuses[ld.m_lStartEU + 0];
                    SmEUData& eu1 = data->m_vEdgeuses[ld.m_lStartEU + 1];
                    if (eu0.m_lEdge == eu1.m_lEdge && eu0.m_bOrientation != eu1.m_bOrientation)
                    {
                        const double u0 = (eu0.m_bOrientation == FALSE) ? u_min : u_max;
                        const double u1 = (eu0.m_bOrientation == FALSE) ? u_max : u_min;
                        eu0.m_lUVCurve = add_uv_line(u0, v_min, u0, v_max);
                        eu1.m_lUVCurve = add_uv_line(u1, v_min, u1, v_max);
                        if (eu0.m_lUVCurve != SM_UNDEF_ULONG && eu1.m_lUVCurve != SM_UNDEF_ULONG)
                        {
                            face_has_uv = true;
                            rect_trim = TRUE;
                        }
                    }
                }
                else if (dynamic_cast<SmTorus*>(surf) != nullptr && ld.m_lNumEU == 4)
                {
                    SmEUData& eu0 = data->m_vEdgeuses[ld.m_lStartEU + 0];
                    SmEUData& eu1 = data->m_vEdgeuses[ld.m_lStartEU + 1];
                    SmEUData& eu2 = data->m_vEdgeuses[ld.m_lStartEU + 2];
                    SmEUData& eu3 = data->m_vEdgeuses[ld.m_lStartEU + 3];
                    if (eu0.m_lEdge == eu2.m_lEdge &&
                        eu1.m_lEdge == eu3.m_lEdge &&
                        eu0.m_lEdge != eu1.m_lEdge &&
                        eu0.m_bOrientation != eu2.m_bOrientation &&
                        eu1.m_bOrientation != eu3.m_bOrientation)
                    {
                        const double u0 = (eu0.m_bOrientation == FALSE) ? u_min : u_max;
                        const double u2 = (eu0.m_bOrientation == FALSE) ? u_max : u_min;
                        const double v1 = (eu1.m_bOrientation == TRUE) ? v_min : v_max;
                        const double v3 = (eu1.m_bOrientation == TRUE) ? v_max : v_min;
                        eu0.m_lUVCurve = add_uv_line(u0, v_min, u0, v_max);
                        eu1.m_lUVCurve = add_uv_line(u_min, v1, u_max, v1);
                        eu2.m_lUVCurve = add_uv_line(u2, v_min, u2, v_max);
                        eu3.m_lUVCurve = add_uv_line(u_min, v3, u_max, v3);
                        if (eu0.m_lUVCurve != SM_UNDEF_ULONG &&
                            eu1.m_lUVCurve != SM_UNDEF_ULONG &&
                            eu2.m_lUVCurve != SM_UNDEF_ULONG &&
                            eu3.m_lUVCurve != SM_UNDEF_ULONG)
                        {
                            face_has_uv = true;
                            rect_trim = TRUE;
                        }
                    }
                }
            }

            if (!face_has_uv)
                all_faces_have_uv = false;

            SmFaceData fd;
            fd.m_lSurface = si;
            fd.m_lStartLoop = loop_start;
            fd.m_lNumLoops = loop_count;
            fd.m_vUVDomain = uv_dom;
            fd.m_bRectangularTrim = rect_trim;

            const ULONG fi = data->m_vFaces.GetSize();
            data->m_vFaces.Add(fd);
            built_faces.push_back({fi, face_same_sense});
        }

        if (built_faces.empty())
        {
            delete data;
            return nullptr;
        }

        // Link radial edgeuse rings around every SmEdge
        // Convention (SmBrepData.h): positive index i -> EU[i].m_pEdgeuse1,
        // negative index -(i+1) -> EU[i].m_pEdgeuse2.
        for (ULONG ei = 0; ei < data->m_vEdges.GetSize(); ++ei)
        {
            if (ei >= edge_eus.size() || edge_eus[ei].empty())
                continue;
            const auto& ring = edge_eus[ei];
            const size_t k = ring.size();
            data->m_vEdges[ei].m_lPrimEU = static_cast<long>(ring[0]);
            for (size_t i = 0; i < k; ++i)
            {
                const ULONG cur = ring[i];
                const ULONG nxt = ring[(i + 1) % k];
                data->m_vEdgeuses[cur].m_lNextEU = -static_cast<long>(cur) - 1;
                data->m_vEdgeuses[cur].m_lMateNextEU = static_cast<long>(nxt);
            }
        }

        // Populate mated SmFaceuseData / SmShellData / SmRegionData
        // Region 0 = infinite void (outward faceuses), Region 1 = solid (inward faceuses)
        const ULONG n_faces = static_cast<ULONG>(built_faces.size());

        // Shell 0 (outer / infinite void region)
        const ULONG fu0_start = data->m_vFaceuses.GetSize();
        for (const auto& bf : built_faces)
        {
            SmFaceuseData fud;
            fud.m_lFace = bf.face_idx;
            fud.m_bOrientation = bf.same_sense ? TRUE : FALSE;
            data->m_vFaceuses.Add(fud);
        }

        if (is_closed_solid)
        {
            // Shell 1 (inner / solid region)
            const ULONG fu1_start = data->m_vFaceuses.GetSize();
            for (const auto& bf : built_faces)
            {
                SmFaceuseData fud;
                fud.m_lFace = bf.face_idx;
                fud.m_bOrientation = bf.same_sense ? FALSE : TRUE;
                data->m_vFaceuses.Add(fud);
            }

            SmShellData sh0;
            sh0.m_lShellType = 0;
            sh0.m_lFaceuseStart = fu0_start;
            sh0.m_lNumFaceuses = n_faces;
            data->m_vShells.Add(sh0);

            SmShellData sh1;
            sh1.m_lShellType = 0;
            sh1.m_lFaceuseStart = fu1_start;
            sh1.m_lNumFaceuses = n_faces;
            data->m_vShells.Add(sh1);

            SmRegionData r0; // infinite void region
            r0.m_lStartShell = 0;
            r0.m_lNumShells = 1;
            r0.m_bIsVoidFlag = TRUE;
            data->m_vRegions.Add(r0);

            SmRegionData r1; // solid region
            r1.m_lStartShell = 1;
            r1.m_lNumShells = 1;
            r1.m_bIsVoidFlag = FALSE;
            data->m_vRegions.Add(r1);

            data->m_lStartRegion = 0;
            data->m_lNumRegions = 2;
        }
        else
        {
            SmShellData sh0;
            sh0.m_lShellType = 0;
            sh0.m_lFaceuseStart = fu0_start;
            sh0.m_lNumFaceuses = n_faces;
            data->m_vShells.Add(sh0);

            SmRegionData r0;
            r0.m_lStartShell = 0;
            r0.m_lNumShells = 1;
            r0.m_bIsVoidFlag = TRUE;
            data->m_vRegions.Add(r0);

            data->m_lStartRegion = 0;
            data->m_lNumRegions = 1;
        }

        SmBrep* brep = new (ctx) SmBrep();
        SmTArray<SmAttribute*> attrs;
        const SmStatus st = brep->MakeTopologyFromData(
            data,
            attrs,
            (opts.rebuild_uv_trim_curves && !all_faces_have_uv) ? TRUE : FALSE,
            /*bAddAnalytics=*/FALSE,
            /*bForceSameTol=*/FALSE,
            /*bCheckUVTrimCurves=*/FALSE,
            /*bAlwaysHeal=*/opts.heal ? TRUE : FALSE,
            /*bHealerIsEnabled=*/opts.heal ? TRUE : FALSE);

        delete data;

        if (st != SM_SUCCESS)
        {
            delete brep;
            warnings.push_back("Shell #" + std::to_string(shell_id) +
                               ": MakeTopologyFromData failed with status " + std::to_string(st));
            return nullptr;
        }

        if (opts.heal)
        {
            SmApiHealBrep(brep);
        }

        return brep;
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
                if (SmBrep* b = importer.BuildBrepFromShell(shell_id, true))
                {
                    result.breps.push_back(b);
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
                if (SmBrep* b = importer.BuildBrepFromShell(shell_id, true))
                {
                    result.breps.push_back(b);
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
            if (SmBrep* b = importer.BuildBrepFromShell(id, true))
            {
                result.breps.push_back(b);
                ++result.shell_count;
            }
        }
        else if (ent->HasRecord("OPEN_SHELL"))
        {
            if (SmBrep* b = importer.BuildBrepFromShell(id, false))
            {
                result.breps.push_back(b);
                ++result.shell_count;
            }
        }
    }

    result.warnings.insert(result.warnings.end(),
                           importer.warnings.begin(),
                           importer.warnings.end());
    result.ok = !result.breps.empty();
    if (!result.ok && result.error.empty())
    {
        result.error = "No supported B-Rep solids or shells found in STEP data";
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
