// SPDX-License-Identifier: Apache-2.0
#include "smlib_step/smlib_step.h"

#include <SmApiGeneral.h>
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
#include <SmSurface.h>
#include <SmTArray.h>
#include <SmTorus.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace smlib_step
{
namespace
{

constexpr double kPi = 3.1415926535897932384626433832795;
constexpr double kDegToRad = kPi / 180.0;

std::string FmtReal(double v)
{
    if (std::fabs(v) < 1e-15)
        v = 0.0;
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.12G", v);
    std::string s(buf);
    if (s.find('.') == std::string::npos && s.find('E') == std::string::npos && s.find('e') == std::string::npos)
        s += '.';
    return s;
}

std::string StepBool(bool b)
{
    return b ? ".T." : ".F.";
}

std::string EscapeStr(const std::string& s)
{
    std::string out;
    out.reserve(s.size());
    for (char c : s)
    {
        if (c == '\'')
            out += "''";
        else
            out += c;
    }
    return out;
}

std::string CurveFormName(SmBSplineCurveForm f)
{
    switch (f)
    {
    case SM_CF_POLYLINE_FORM:   return ".POLYLINE_FORM.";
    case SM_CF_CIRCULAR_ARC:    return ".CIRCULAR_ARC.";
    case SM_CF_ELLIPTIC_ARC:    return ".ELLIPTIC_ARC.";
    case SM_CF_PARABOLIC_ARC:   return ".PARABOLIC_ARC.";
    case SM_CF_HYPERBOLIC_ARC:  return ".HYPERBOLIC_ARC.";
    default:                    return ".UNSPECIFIED.";
    }
}

std::string SurfFormName(SmBSplineSurfaceForm f)
{
    switch (f)
    {
    case SM_SF_PLANE_SURF:              return ".PLANE_SURF.";
    case SM_SF_CYLINDRICAL_SURF:        return ".CYLINDRICAL_SURF.";
    case SM_SF_CONICAL_SURF:            return ".CONICAL_SURF.";
    case SM_SF_SPHERICAL_SURF:          return ".SPHERICAL_SURF.";
    case SM_SF_SURF_OF_REVOLUTION:      return ".SURF_OF_REVOLUTION.";
    case SM_SF_RULED_SURF:              return ".RULED_SURF.";
    case SM_SF_GENERALIZED_CONE:        return ".GENERALIZED_CONE.";
    case SM_SF_QUADRIC_SURF:            return ".QUADRIC_SURF.";
    case SM_SF_SURF_OF_LINEAR_EXTRUSION:return ".SURF_OF_LINEAR_EXTRUSION.";
    default:                            return ".UNSPECIFIED.";
    }
}

std::string KnotTypeName(SmKnotType k)
{
    switch (k)
    {
    case SM_KT_UNIFORM_KNOTS:           return ".UNIFORM_KNOTS.";
    case SM_KT_QUASI_UNIFORM_KNOTS:     return ".QUASI_UNIFORM_KNOTS.";
    case SM_KT_PIECEWISE_BEZIER_KNOTS:  return ".PIECEWISE_BEZIER_KNOTS.";
    default:                            return ".UNSPECIFIED.";
    }
}

class StepWriter
{
public:
    explicit StepWriter(double scale_out, bool write_analytics, SmContext* ctx)
        : m_scale(scale_out), m_writeAnalytics(write_analytics), m_ctx(ctx)
    {
    }

    int Emit(const std::string& body)
    {
        int id = m_nextId++;
        m_lines.push_back("#" + std::to_string(id) + "=" + body + ";");
        return id;
    }

    int Point(const SmPoint3d& p)
    {
        return Emit("CARTESIAN_POINT('',(" +
                    FmtReal(p.x * m_scale) + "," +
                    FmtReal(p.y * m_scale) + "," +
                    FmtReal(p.z * m_scale) + "))");
    }

    int Dir(const SmVector3d& v)
    {
        double len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
        double x = len > 0.0 ? v.x / len : 0.0;
        double y = len > 0.0 ? v.y / len : 0.0;
        double z = len > 0.0 ? v.z / len : 1.0;
        return Emit("DIRECTION('',(" + FmtReal(x) + "," + FmtReal(y) + "," + FmtReal(z) + "))");
    }

    int Vector(const SmVector3d& v, double mag)
    {
        int d = Dir(v);
        return Emit("VECTOR('',#" + std::to_string(d) + "," + FmtReal(mag) + ")");
    }

    int Axis2(const SmAxis2Placement& ax)
    {
        int p = Point(ax.GetOrigin());
        SmVector3d xAxis = ax.GetXAxis();
        SmVector3d zAxis = ax.GetZAxis();
        int dz = Dir(zAxis);
        int dx = Dir(xAxis);
        return Emit("AXIS2_PLACEMENT_3D('',#" + std::to_string(p) +
                    ",#" + std::to_string(dz) + ",#" + std::to_string(dx) + ")");
    }

    int ExportBSplineCurve(const SmBSplineCurve* bc)
    {
        ULONG dim = 3, deg = 1;
        SmTArray<SmPoint3d> cps;
        SmBSplineCurveForm form = SM_CF_UNSPECIFIED;
        SmTArray<ULONG> mults;
        SmTArray<double> knots;
        SmKnotType kt = SM_KT_UNSPECIFIED;
        SmTArray<double> weights;

        if (bc->GetCanonical(dim, deg, cps, form, mults, knots, kt, weights) != SM_SUCCESS)
            return -1;
        if (cps.GetSize() == 0 || knots.GetSize() == 0)
            return -1;

        std::string cpList = "(";
        for (ULONG i = 0; i < cps.GetSize(); ++i)
        {
            if (i > 0) cpList += ",";
            cpList += "#" + std::to_string(Point(cps[i]));
        }
        cpList += ")";

        std::string multList = "(";
        for (ULONG i = 0; i < mults.GetSize(); ++i)
        {
            if (i > 0) multList += ",";
            multList += std::to_string(mults[i]);
        }
        multList += ")";

        std::string knotList = "(";
        for (ULONG i = 0; i < knots.GetSize(); ++i)
        {
            if (i > 0) knotList += ",";
            knotList += FmtReal(knots[i]);
        }
        knotList += ")";

        if (weights.GetSize() == cps.GetSize())
        {
            std::string wList = "(";
            for (ULONG i = 0; i < weights.GetSize(); ++i)
            {
                if (i > 0) wList += ",";
                wList += FmtReal(weights[i]);
            }
            wList += ")";

            std::string body =
                "(\n"
                "  BOUNDED_CURVE()\n"
                "  B_SPLINE_CURVE(" + std::to_string(deg) + "," + cpList + "," + CurveFormName(form) + ",.F.,.F.)\n"
                "  B_SPLINE_CURVE_WITH_KNOTS(" + multList + "," + knotList + "," + KnotTypeName(kt) + ")\n"
                "  CURVE()\n"
                "  GEOMETRIC_REPRESENTATION_ITEM()\n"
                "  RATIONAL_B_SPLINE_CURVE(" + wList + ")\n"
                "  REPRESENTATION_ITEM('')\n"
                ")";
            return Emit(body);
        }

        return Emit("B_SPLINE_CURVE_WITH_KNOTS(''," + std::to_string(deg) + "," + cpList + "," +
                    CurveFormName(form) + ",.F.,.F.," + multList + "," + knotList + "," +
                    KnotTypeName(kt) + ")");
    }

    int ExportCurve(const SmCurve* c)
    {
        if (!c) return -1;

        if (m_writeAnalytics)
        {
            if (const auto* ln = dynamic_cast<const SmLine*>(c))
            {
                SmPoint3d pt;
                SmVector3d unitVec;
                double scale = 1.0;
                SmExtent1d dom;
                if (ln->GetCanonical(pt, unitVec, scale, dom) == SM_SUCCESS)
                {
                    int p = Point(pt);
                    int v = Vector(unitVec, scale * m_scale);
                    return Emit("LINE('',#" + std::to_string(p) + ",#" + std::to_string(v) + ")");
                }
            }
            if (const auto* ci = dynamic_cast<const SmCircle*>(c))
            {
                SmAxis2Placement ax;
                double r = 0.0;
                if (ci->GetCanonical(ax, r) == SM_SUCCESS)
                {
                    int a = Axis2(ax);
                    return Emit("CIRCLE('',#" + std::to_string(a) + "," + FmtReal(r * m_scale) + ")");
                }
            }
            if (const auto* el = dynamic_cast<const SmEllipse*>(c))
            {
                SmAxis2Placement ax;
                double r1 = 0.0, r2 = 0.0;
                if (el->GetCanonical(ax, r1, r2) == SM_SUCCESS)
                {
                    int a = Axis2(ax);
                    return Emit("ELLIPSE('',#" + std::to_string(a) + "," +
                                FmtReal(r1 * m_scale) + "," + FmtReal(r2 * m_scale) + ")");
                }
            }
        }

        if (const auto* bc = dynamic_cast<const SmBSplineCurve*>(c))
            return ExportBSplineCurve(bc);

        return -1;
    }

    int ExportBSplineSurface(const SmBSplineSurface* bs)
    {
        ULONG uDeg = 1, vDeg = 1;
        SmTArray<SmPoint3d> cps;
        SmBSplineSurfaceForm form = SM_SF_UNSPECIFIED;
        SmTArray<ULONG> uMults, vMults;
        SmTArray<double> uKnots, vKnots;
        SmKnotType kt = SM_KT_UNSPECIFIED;
        SmTArray<double> weights;

        if (bs->GetCanonical(uDeg, vDeg, cps, form, uMults, vMults, uKnots, vKnots, kt, weights) != SM_SUCCESS)
            return -1;
        if (cps.GetSize() == 0 || uKnots.GetSize() == 0 || vKnots.GetSize() == 0)
            return -1;

        ULONG sumU = 0, sumV = 0;
        for (ULONG i = 0; i < uMults.GetSize(); ++i) sumU += uMults[i];
        for (ULONG i = 0; i < vMults.GetSize(); ++i) sumV += vMults[i];
        ULONG nU = (sumU > uDeg + 1) ? (sumU - uDeg - 1) : 0;
        ULONG nV = (sumV > vDeg + 1) ? (sumV - vDeg - 1) : 0;
        if (nU == 0 || nV == 0 || nU * nV != cps.GetSize())
            return -1;

        std::string cpGrid = "(";
        for (ULONG i = 0; i < nU; ++i)
        {
            if (i > 0) cpGrid += ",";
            cpGrid += "(";
            for (ULONG j = 0; j < nV; ++j)
            {
                if (j > 0) cpGrid += ",";
                cpGrid += "#" + std::to_string(Point(cps[i * nV + j]));
            }
            cpGrid += ")";
        }
        cpGrid += ")";

        auto fmtULong = [](const SmTArray<ULONG>& arr) {
            std::string s = "(";
            for (ULONG i = 0; i < arr.GetSize(); ++i) {
                if (i > 0) s += ",";
                s += std::to_string(arr[i]);
            }
            return s + ")";
        };
        auto fmtDbl = [](const SmTArray<double>& arr) {
            std::string s = "(";
            for (ULONG i = 0; i < arr.GetSize(); ++i) {
                if (i > 0) s += ",";
                s += FmtReal(arr[i]);
            }
            return s + ")";
        };

        std::string um = fmtULong(uMults);
        std::string vm = fmtULong(vMults);
        std::string uk = fmtDbl(uKnots);
        std::string vk = fmtDbl(vKnots);

        if (weights.GetSize() == cps.GetSize())
        {
            std::string wGrid = "(";
            for (ULONG i = 0; i < nU; ++i)
            {
                if (i > 0) wGrid += ",";
                wGrid += "(";
                for (ULONG j = 0; j < nV; ++j)
                {
                    if (j > 0) wGrid += ",";
                    wGrid += FmtReal(weights[i * nV + j]);
                }
                wGrid += ")";
            }
            wGrid += ")";

            std::string body =
                "(\n"
                "  BOUNDED_SURFACE()\n"
                "  B_SPLINE_SURFACE(" + std::to_string(uDeg) + "," + std::to_string(vDeg) + "," + cpGrid + "," +
                SurfFormName(form) + ",.F.,.F.,.F.)\n"
                "  B_SPLINE_SURFACE_WITH_KNOTS(" + um + "," + vm + "," + uk + "," + vk + "," + KnotTypeName(kt) + ")\n"
                "  GEOMETRIC_REPRESENTATION_ITEM()\n"
                "  RATIONAL_B_SPLINE_SURFACE(" + wGrid + ")\n"
                "  REPRESENTATION_ITEM('')\n"
                "  SURFACE()\n"
                ")";
            return Emit(body);
        }

        return Emit("B_SPLINE_SURFACE_WITH_KNOTS(''," + std::to_string(uDeg) + "," + std::to_string(vDeg) + "," +
                    cpGrid + "," + SurfFormName(form) + ",.F.,.F.,.F.," +
                    um + "," + vm + "," + uk + "," + vk + "," + KnotTypeName(kt) + ")");
    }

    int ExportSurface(const SmSurface* s)
    {
        if (!s) return -1;

        if (m_writeAnalytics)
        {
            if (const auto* pl = dynamic_cast<const SmPlane*>(s))
            {
                SmAxis2Placement ax;
                if (pl->GetCanonical(ax) == SM_SUCCESS)
                {
                    return Emit("PLANE('',#" + std::to_string(Axis2(ax)) + ")");
                }
            }
            if (const auto* cy = dynamic_cast<const SmCylinder*>(s))
            {
                SmAxis2Placement ax;
                double r = 0.0;
                if (cy->GetCanonical(ax, r) == SM_SUCCESS)
                {
                    return Emit("CYLINDRICAL_SURFACE('',#" + std::to_string(Axis2(ax)) + "," +
                                FmtReal(r * m_scale) + ")");
                }
            }
            if (const auto* co = dynamic_cast<const SmCone*>(s))
            {
                SmAxis2Placement ax;
                double r = 0.0, semiDeg = 0.0;
                if (co->GetCanonical(ax, r, semiDeg) == SM_SUCCESS)
                {
                    return Emit("CONICAL_SURFACE('',#" + std::to_string(Axis2(ax)) + "," +
                                FmtReal(r * m_scale) + "," + FmtReal(semiDeg * kDegToRad) + ")");
                }
            }
            if (const auto* sp = dynamic_cast<const SmSphere*>(s))
            {
                SmAxis2Placement ax;
                double r = 0.0;
                if (sp->GetCanonical(ax, r) == SM_SUCCESS)
                {
                    return Emit("SPHERICAL_SURFACE('',#" + std::to_string(Axis2(ax)) + "," +
                                FmtReal(r * m_scale) + ")");
                }
            }
            if (const auto* tr = dynamic_cast<const SmTorus*>(s))
            {
                SmAxis2Placement ax;
                double majR = 0.0, minR = 0.0;
                if (tr->GetCanonical(ax, majR, minR) == SM_SUCCESS)
                {
                    return Emit("TOROIDAL_SURFACE('',#" + std::to_string(Axis2(ax)) + "," +
                                FmtReal(majR * m_scale) + "," + FmtReal(minR * m_scale) + ")");
                }
            }
        }

        if (const auto* bs = dynamic_cast<const SmBSplineSurface*>(s))
            return ExportBSplineSurface(bs);

        return -1;
    }

    std::string BuildFile(const ExportOptions& opts,
                          const std::vector<int>& shapeItems,
                          size_t& outEntityCount)
    {
        std::ostringstream oss;
        oss << "ISO-10303-21;\n";
        oss << "HEADER;\n";
        oss << "FILE_DESCRIPTION(('SMLibStep B-Rep Export'),'2;1');\n";
        oss << "FILE_NAME('" << EscapeStr(opts.name) << ".stp','2026-01-01T00:00:00',('"
            << EscapeStr(opts.author) << "'),('" << EscapeStr(opts.organization)
            << "'),'SMLibStep','SMLibStep','');\n";
        oss << "FILE_SCHEMA(('" << EscapeStr(opts.schema) << "'));\n";
        oss << "ENDSEC;\n";
        oss << "DATA;\n";

        int worldOrigin = Emit("CARTESIAN_POINT('',(0.,0.,0.))");
        int worldZ = Emit("DIRECTION('',(0.,0.,1.))");
        int worldX = Emit("DIRECTION('',(1.,0.,0.))");
        int worldAx = Emit("AXIS2_PLACEMENT_3D('',#" + std::to_string(worldOrigin) +
                           ",#" + std::to_string(worldZ) + ",#" + std::to_string(worldX) + ")");

        int appCtx = Emit("APPLICATION_CONTEXT('automotive design')");
        Emit("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#" +
             std::to_string(appCtx) + ")");
        int prodCtx = Emit("PRODUCT_CONTEXT('',#" + std::to_string(appCtx) + ",'mechanical')");
        int product = Emit("PRODUCT('" + EscapeStr(opts.name) + "','" + EscapeStr(opts.name) +
                           "','',(#" + std::to_string(prodCtx) + "))");
        int pdf = Emit("PRODUCT_DEFINITION_FORMATION('','',#" + std::to_string(product) + ")");
        int pdc = Emit("PRODUCT_DEFINITION_CONTEXT('part definition',#" + std::to_string(appCtx) + ",'design')");
        int pd = Emit("PRODUCT_DEFINITION('design','',#" + std::to_string(pdf) + ",#" + std::to_string(pdc) + ")");
        int pds = Emit("PRODUCT_DEFINITION_SHAPE('','',#" + std::to_string(pd) + ")");

        std::string lenUnit = (opts.unit == LengthUnit::Metre)
            ? "(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.))"
            : "(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))";
        int uLen = Emit(lenUnit);
        int uAng = Emit("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        int uSol = Emit("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
        int uncert = Emit("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-06),#" +
                          std::to_string(uLen) + ",'distance_accuracy_value','confusion accuracy')");
        int geomCtx = Emit("(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#" +
                           std::to_string(uncert) + "))GLOBAL_UNIT_ASSIGNED_CONTEXT((#" +
                           std::to_string(uLen) + ",#" + std::to_string(uAng) + ",#" +
                           std::to_string(uSol) + "))REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY'))");

        std::string itemList = "(#" + std::to_string(worldAx);
        for (int sid : shapeItems)
            itemList += ",#" + std::to_string(sid);
        itemList += ")";

        int shapeRep = Emit("ADVANCED_BREP_SHAPE_REPRESENTATION('" + EscapeStr(opts.name) + "'," +
                            itemList + ",#" + std::to_string(geomCtx) + ")");
        Emit("SHAPE_DEFINITION_REPRESENTATION(#" + std::to_string(pds) + ",#" + std::to_string(shapeRep) + ")");

        for (const auto& line : m_lines)
            oss << line << "\n";

        oss << "ENDSEC;\n";
        oss << "END-ISO-10303-21;\n";

        outEntityCount = m_lines.size();
        return oss.str();
    }

private:
    double m_scale = 1.0;
    bool m_writeAnalytics = true;
    SmContext* m_ctx = nullptr;
    int m_nextId = 1;
    std::vector<std::string> m_lines;
};

} // namespace

ExportResult WriteStepString(const SmBrep* brep,
                             const ExportOptions& opts,
                             SmContext* context)
{
    ExportResult res;
    if (!brep)
    {
        res.error = "Null SmBrep pointer";
        return res;
    }

    SmContext* ctx = context ? context : SmApiGetOrCreateContext();
    if (!ctx)
    {
        res.error = "Failed to obtain SmContext";
        return res;
    }

    SmBrepData data;
    SmTArray<SmAttribute*> attrs;
    SmStatus st = data.FromBrep(*brep, attrs);
    if (st != SM_SUCCESS)
    {
        res.error = "SmBrepData::FromBrep failed with status " + std::to_string(static_cast<int>(st));
        return res;
    }

    const double scale_out = (opts.unit == LengthUnit::Metre) ? 1.0e-3 : 1.0;
    StepWriter w(scale_out, opts.write_analytics, ctx);

    // Export vertices
    std::vector<int> vtxIds(data.m_vVertices.GetSize(), -1);
    for (ULONG i = 0; i < data.m_vVertices.GetSize(); ++i)
    {
        int cp = w.Point(data.m_vVertices[i].m_vPoint);
        vtxIds[i] = w.Emit("VERTEX_POINT('',#" + std::to_string(cp) + ")");
    }
    res.vertex_count = data.m_vVertices.GetSize();

    // Export 3D curves & surfaces first (surfaces are referenced by seam PCURVEs)
    std::vector<int> curveIds(data.m_v3DCurves.GetSize(), -1);
    for (ULONG i = 0; i < data.m_v3DCurves.GetSize(); ++i)
    {
        curveIds[i] = w.ExportCurve(data.m_v3DCurves[i]);
    }
    std::vector<int> surfIds(data.m_vSurfaces.GetSize(), -1);
    for (ULONG i = 0; i < data.m_vSurfaces.GetSize(); ++i)
    {
        surfIds[i] = w.ExportSurface(data.m_vSurfaces[i]);
    }

    // Detect seam edges (edges appearing twice in the same loop with UV curves)
    struct SeamInfo
    {
        ULONG surfIdx = SM_UNDEF_ULONG;
        ULONG eu0 = SM_UNDEF_ULONG;
        ULONG eu1 = SM_UNDEF_ULONG;
    };
    std::unordered_map<ULONG, SeamInfo> seamEdges;
    for (ULONG f = 0; f < data.m_vFaces.GetSize(); ++f)
    {
        const SmFaceData& fd = data.m_vFaces[f];
        if (fd.m_lSurface >= surfIds.size() || surfIds[fd.m_lSurface] < 0)
            continue;
        for (ULONG l = 0; l < fd.m_lNumLoops; ++l)
        {
            ULONG loopIdx = fd.m_lStartLoop + l;
            if (loopIdx >= data.m_vLoops.GetSize())
                break;
            const SmLoopData& ld = data.m_vLoops[loopIdx];
            if (ld.m_lLoopType == 1)
                continue;
            std::unordered_map<ULONG, std::vector<ULONG>> seen;
            for (ULONG k = 0; k < ld.m_lNumEU; ++k)
            {
                ULONG euIdx = ld.m_lStartEU + k;
                if (euIdx >= data.m_vEdgeuses.GetSize())
                    break;
                const SmEUData& eud = data.m_vEdgeuses[euIdx];
                seen[eud.m_lEdge].push_back(euIdx);
            }
            for (const auto& kv : seen)
            {
                if (kv.second.size() == 2 && seamEdges.find(kv.first) == seamEdges.end())
                {
                    seamEdges[kv.first] = SeamInfo{fd.m_lSurface, kv.second[0], kv.second[1]};
                }
            }
        }
    }

    int p2dCtxId = -1;
    auto emitPcurve = [&](ULONG euIdx, ULONG surfIdx) -> int {
        if (euIdx >= data.m_vEdgeuses.GetSize() || surfIdx >= data.m_vSurfaces.GetSize())
            return -1;
        const SmEUData& eud = data.m_vEdgeuses[euIdx];
        if (eud.m_lUVCurve >= data.m_vUVCurves.GetSize() || !data.m_vUVCurves[eud.m_lUVCurve])
            return -1;
        SmCurve* uvc = data.m_vUVCurves[eud.m_lUVCurve];
        const SmExtent1d iv = uvc->GetNaturalInterval();
        SmPoint3d p0, p1;
        if (uvc->EvaluatePoint(iv.GetMin(), p0) != SM_SUCCESS ||
            uvc->EvaluatePoint(iv.GetMax(), p1) != SM_SUCCESS)
            return -1;

        double u0 = p0[0], v0 = p0[1], u1 = p1[0], v1 = p1[1];
        const SmSurface* surf = data.m_vSurfaces[surfIdx];
        if (dynamic_cast<const SmSphere*>(surf) != nullptr)
        {
            u0 *= 2.0 * kPi;
            u1 *= 2.0 * kPi;
            v0 = (v0 - 0.5) * kPi;
            v1 = (v1 - 0.5) * kPi;
        }
        else if (dynamic_cast<const SmTorus*>(surf) != nullptr)
        {
            u0 *= 2.0 * kPi;
            u1 *= 2.0 * kPi;
            v0 *= 2.0 * kPi;
            v1 *= 2.0 * kPi;
        }
        else if (const auto* cy = dynamic_cast<const SmCylinder*>(surf))
        {
            SmAxis2Placement ax;
            double r = 0.0;
            SmPoint3d q0, q1;
            if (cy->GetCanonical(ax, r) != SM_SUCCESS ||
                cy->EvaluatePoint(SmPoint2d(p0[0], p0[1]), q0) != SM_SUCCESS ||
                cy->EvaluatePoint(SmPoint2d(p1[0], p1[1]), q1) != SM_SUCCESS)
                return -1;
            const SmPoint3d orig = ax.GetOrigin();
            const SmVector3d zDir = ax.GetZAxis();
            const SmVector3d d0 = q0 - orig;
            const SmVector3d d1 = q1 - orig;
            u0 *= 2.0 * kPi;
            u1 *= 2.0 * kPi;
            v0 = (d0[0] * zDir[0] + d0[1] * zDir[1] + d0[2] * zDir[2]) * scale_out;
            v1 = (d1[0] * zDir[0] + d1[1] * zDir[1] + d1[2] * zDir[2]) * scale_out;
        }
        else if (const auto* co = dynamic_cast<const SmCone*>(surf))
        {
            SmAxis2Placement ax;
            double r = 0.0, semiDeg = 0.0;
            SmPoint3d q0, q1;
            if (co->GetCanonical(ax, r, semiDeg) != SM_SUCCESS ||
                co->EvaluatePoint(SmPoint2d(p0[0], p0[1]), q0) != SM_SUCCESS ||
                co->EvaluatePoint(SmPoint2d(p1[0], p1[1]), q1) != SM_SUCCESS)
                return -1;
            const SmPoint3d orig = ax.GetOrigin();
            const SmVector3d zDir = ax.GetZAxis();
            const SmVector3d d0 = q0 - orig;
            const SmVector3d d1 = q1 - orig;
            u0 *= 2.0 * kPi;
            u1 *= 2.0 * kPi;
            v0 = (d0[0] * zDir[0] + d0[1] * zDir[1] + d0[2] * zDir[2]) * scale_out;
            v1 = (d1[0] * zDir[0] + d1[1] * zDir[1] + d1[2] * zDir[2]) * scale_out;
        }
        else
        {
            // Avoid emitting unverified PCURVEs for non-analytic surfaces that could confuse external kernels.
            return -1;
        }

        const double du = u1 - u0;
        const double dv = v1 - v0;
        const double len = std::hypot(du, dv);
        if (len < 1e-12)
            return -1;

        if (p2dCtxId < 0)
        {
            p2dCtxId = w.Emit("(GEOMETRIC_REPRESENTATION_CONTEXT(2)PARAMETRIC_REPRESENTATION_CONTEXT()REPRESENTATION_CONTEXT('2D SPACE',''))");
        }
        const int ptId = w.Emit("CARTESIAN_POINT('',(" + FmtReal(u0) + "," + FmtReal(v0) + "))");
        const int dirId = w.Emit("DIRECTION('',(" + FmtReal(du / len) + "," + FmtReal(dv / len) + "))");
        const int vecId = w.Emit("VECTOR('',#" + std::to_string(dirId) + ",1.)");
        const int lineId = w.Emit("LINE('',#" + std::to_string(ptId) + ",#" + std::to_string(vecId) + ")");
        const int defId = w.Emit("DEFINITIONAL_REPRESENTATION('',(#" + std::to_string(lineId) + "),#" + std::to_string(p2dCtxId) + ")");
        return w.Emit("PCURVE('',#" + std::to_string(surfIds[surfIdx]) + ",#" + std::to_string(defId) + ")");
    };

    std::vector<int> edgeIds(data.m_vEdges.GetSize(), -1);
    for (ULONG i = 0; i < data.m_vEdges.GetSize(); ++i)
    {
        const SmEdgeData& ed = data.m_vEdges[i];
        if (ed.m_lStartVertex >= data.m_vVertices.GetSize() ||
            ed.m_lEndVertex >= data.m_vVertices.GetSize() ||
            ed.m_lCurve >= data.m_v3DCurves.GetSize() ||
            curveIds[ed.m_lCurve] < 0)
            continue;

        int edgeGeomId = curveIds[ed.m_lCurve];
        auto sit = seamEdges.find(i);
        if (sit != seamEdges.end())
        {
            const int pc0 = emitPcurve(sit->second.eu0, sit->second.surfIdx);
            const int pc1 = emitPcurve(sit->second.eu1, sit->second.surfIdx);
            if (pc0 >= 0 && pc1 >= 0)
            {
                edgeGeomId = w.Emit("SEAM_CURVE('',#" + std::to_string(curveIds[ed.m_lCurve]) +
                                    ",(#" + std::to_string(pc0) + ",#" + std::to_string(pc1) +
                                    "),.PCURVE_S1.)");
            }
        }

        edgeIds[i] = w.Emit("EDGE_CURVE('',#" + std::to_string(vtxIds[ed.m_lStartVertex]) +
                            ",#" + std::to_string(vtxIds[ed.m_lEndVertex]) +
                            ",#" + std::to_string(edgeGeomId) + ",.T.)");
    }
    res.edge_count = data.m_vEdges.GetSize();

    // Export loops helper
    auto exportLoop = [&](ULONG loopIdx) -> int {
        if (loopIdx >= data.m_vLoops.GetSize())
            return -1;
        const SmLoopData& ld = data.m_vLoops[loopIdx];
        if (ld.m_lLoopType == 1)
        {
            if (ld.m_lVertex < vtxIds.size() && vtxIds[ld.m_lVertex] >= 0)
                return w.Emit("VERTEX_LOOP('',#" + std::to_string(vtxIds[ld.m_lVertex]) + ")");
            return -1;
        }
        std::vector<int> oEdges;
        for (ULONG k = 0; k < ld.m_lNumEU; ++k)
        {
            ULONG euIdx = ld.m_lStartEU + k;
            if (euIdx >= data.m_vEdgeuses.GetSize())
                break;
            const SmEUData& eud = data.m_vEdgeuses[euIdx];
            if (eud.m_lEdge >= edgeIds.size() || edgeIds[eud.m_lEdge] < 0)
                continue;
            bool orient = (eud.m_bOrientation != FALSE);
            oEdges.push_back(w.Emit("ORIENTED_EDGE('',*,*,#" + std::to_string(edgeIds[eud.m_lEdge]) +
                                    "," + StepBool(orient) + ")"));
        }
        if (oEdges.empty())
            return -1;
        std::string list = "(";
        for (size_t i = 0; i < oEdges.size(); ++i)
        {
            if (i > 0) list += ",";
            list += "#" + std::to_string(oEdges[i]);
        }
        list += ")";
        return w.Emit("EDGE_LOOP(''," + list + ")");
    };

    // Export shells (skip region 0 if there are solid regions in a manifold brep)
    std::vector<int> shapeItems;
    ULONG startRegion = 0;
    if (data.m_bManifold == TRUE && data.m_vRegions.GetSize() > 1)
        startRegion = 1;

    size_t exportedFaces = 0;
    for (ULONG r = startRegion; r < data.m_vRegions.GetSize(); ++r)
    {
        const SmRegionData& rd = data.m_vRegions[r];
        if (data.m_bManifold == TRUE && rd.m_bIsVoidFlag == TRUE)
            continue;

        std::vector<int> shellIds;
        for (ULONG s = 0; s < rd.m_lNumShells; ++s)
        {
            ULONG shIdx = rd.m_lStartShell + s;
            if (shIdx >= data.m_vShells.GetSize())
                break;
            const SmShellData& sh = data.m_vShells[shIdx];
            if (sh.m_lShellType != 0)
                continue;

            std::vector<int> faceIds;
            for (ULONG f = 0; f < sh.m_lNumFaceuses; ++f)
            {
                ULONG fuIdx = sh.m_lFaceuseStart + f;
                if (fuIdx >= data.m_vFaceuses.GetSize())
                    break;
                const SmFaceuseData& fud = data.m_vFaceuses[fuIdx];
                if (fud.m_lFace >= data.m_vFaces.GetSize())
                    continue;
                const SmFaceData& fd = data.m_vFaces[fud.m_lFace];
                if (fd.m_lSurface >= surfIds.size() || surfIds[fd.m_lSurface] < 0)
                    continue;

                bool sameSense = (fud.m_bOrientation != FALSE);
                std::vector<int> boundIds;
                for (ULONG l = 0; l < fd.m_lNumLoops; ++l)
                {
                    int lp = exportLoop(fd.m_lStartLoop + l);
                    if (lp < 0)
                        continue;
                    if (l == 0)
                        boundIds.push_back(w.Emit("FACE_OUTER_BOUND('',#" + std::to_string(lp) + "," + StepBool(sameSense) + ")"));
                    else
                        boundIds.push_back(w.Emit("FACE_BOUND('',#" + std::to_string(lp) + "," + StepBool(sameSense) + ")"));
                }
                if (boundIds.empty())
                    continue;

                std::string bList = "(";
                for (size_t i = 0; i < boundIds.size(); ++i)
                {
                    if (i > 0) bList += ",";
                    bList += "#" + std::to_string(boundIds[i]);
                }
                bList += ")";

                faceIds.push_back(w.Emit("ADVANCED_FACE(''," + bList + ",#" +
                                         std::to_string(surfIds[fd.m_lSurface]) + "," +
                                         StepBool(sameSense) + ")"));
                exportedFaces++;
            }

            if (faceIds.empty())
                continue;
            std::string fList = "(";
            for (size_t i = 0; i < faceIds.size(); ++i)
            {
                if (i > 0) fList += ",";
                fList += "#" + std::to_string(faceIds[i]);
            }
            fList += ")";

            if (data.m_bManifold == TRUE)
                shellIds.push_back(w.Emit("CLOSED_SHELL(''," + fList + ")"));
            else
                shellIds.push_back(w.Emit("OPEN_SHELL(''," + fList + ")"));
        }

        if (shellIds.empty())
            continue;

        if (data.m_bManifold == TRUE)
        {
            int outer = shellIds[0];
            if (shellIds.size() == 1)
            {
                shapeItems.push_back(w.Emit("MANIFOLD_SOLID_BREP('" + EscapeStr(opts.name) + "',#" +
                                            std::to_string(outer) + ")"));
            }
            else
            {
                std::string voids = "(";
                for (size_t i = 1; i < shellIds.size(); ++i)
                {
                    if (i > 1) voids += ",";
                    voids += "#" + std::to_string(w.Emit("ORIENTED_CLOSED_SHELL('',*,#" +
                                                         std::to_string(shellIds[i]) + ",.F.)"));
                }
                voids += ")";
                shapeItems.push_back(w.Emit("BREP_WITH_VOIDS('" + EscapeStr(opts.name) + "',#" +
                                            std::to_string(outer) + "," + voids + ")"));
            }
        }
        else
        {
            for (int sid : shellIds)
                shapeItems.push_back(w.Emit("SHELL_BASED_SURFACE_MODEL('',(#" + std::to_string(sid) + "))"));
        }
    }

    res.face_count = exportedFaces;
    if (shapeItems.empty())
    {
        res.error = "No exportable shells/faces found in SmBrep";
        return res;
    }

    res.content = w.BuildFile(opts, shapeItems, res.entity_count);
    res.ok = true;
    return res;
}

ExportResult WriteStepFile(const SmBrep* brep,
                           const std::filesystem::path& path,
                           const ExportOptions& opts,
                           SmContext* context)
{
    ExportResult res = WriteStepString(brep, opts, context);
    if (!res.ok)
        return res;

    std::ofstream ofs(path, std::ios::binary);
    if (!ofs.is_open())
    {
        res.ok = false;
        res.error = "Cannot open output STEP file: " + path.string();
        return res;
    }
    ofs.write(res.content.data(), static_cast<std::streamsize>(res.content.size()));
    const bool writeOk = ofs.good();
    ofs.close();
    res.content.clear();
    res.content.shrink_to_fit();
    if (!writeOk)
    {
        res.ok = false;
        res.error = "Failed to write output STEP file: " + path.string();
    }
    return res;
}

} // namespace smlib_step