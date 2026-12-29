// SPDX-License-Identifier: Apache-2.0
#include "test_helpers.h"

#include <SmApiBrep.h>
#include <SmApiHeal.h>
#include <SmEdgeuse.h>
#include <SmFace.h>
#include <SmFaceuse.h>
#include <SmLoop.h>
#include <SmLoopuse.h>
#include <SmPoly.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <unordered_map>

namespace fs = std::filesystem;
using smlib_step_test::CollectStepFiles;
using smlib_step_test::GetCtx;
using smlib_step_test::GetStats;

TEST_CASE("Local step-models directory")
{
#ifdef STEP_MODELS_DIR
    const fs::path dir = STEP_MODELS_DIR;
    const auto files = CollectStepFiles(dir, false);
    std::printf("\n=== step-models (%zu files) ===\n", files.size());
    REQUIRE(!files.empty());

    SmContext* ctx = GetCtx();
    int passed = 0;
    for (const auto& p : files)
    {
        auto sz = fs::file_size(p);
        auto t0 = std::chrono::steady_clock::now();
        smlib_step::ImportOptions iopts;
        iopts.heal = false;
        iopts.rebuild_uv_trim_curves = true;
        auto ires = smlib_step::ReadStepFile(p, iopts, ctx);
        auto t1 = std::chrono::steady_clock::now();
        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        int totalF = 0, totalE = 0, totalV = 0;
        for (auto* b : ires.breps)
        {
            auto s = GetStats(b, false);
            totalF += s.faces;
            totalE += s.edges;
            totalV += s.vertices;
        }
        bool expOk = false;
        size_t expEnt = 0;
        if (ires.ok && !ires.breps.empty())
        {
            smlib_step::ExportOptions eopts;
            eopts.name = p.stem().string();
            auto eres = smlib_step::WriteStepString(ires.breps[0], eopts, ctx);
            expOk = eres.ok;
            expEnt = eres.entity_count;
        }
        if (ires.ok && expOk)
            ++passed;
        std::printf("  [%s] %-22s %8.1f KB | %6.1f ms | Breps:%zu(S:%zu Sh:%zu) F:%d E:%d V:%d | ReExp:%s(%zu) | Warn:%zu\n",
                    (ires.ok && expOk) ? "PASS" : "FAIL",
                    p.filename().string().c_str(),
                    static_cast<double>(sz) / 1024.0,
                    ms, ires.breps.size(), ires.solid_count, ires.shell_count,
                    totalF, totalE, totalV, expOk ? "OK" : "NO", expEnt, ires.warnings.size());
        if (!ires.warnings.empty())
            std::printf("         warn: %s\n", ires.warnings.front().c_str());
        std::fflush(stdout);
        for (auto* b : ires.breps)
            delete b;
    }
    CHECK(passed == static_cast<int>(files.size()));
#endif
}

TEST_CASE("SampleSpar geometry, normals, and STEP color")
{
#ifdef STEP_MODELS_DIR
    const fs::path spar = fs::path(STEP_MODELS_DIR) / "SampleSpar.stp";
    if (!fs::exists(spar))
        return;

    SmContext* ctx = GetCtx();
    smlib_step::ImportOptions iopts;
    iopts.heal = false;
    iopts.rebuild_uv_trim_curves = true;
    auto ires = smlib_step::ReadStepFile(spar, iopts, ctx);
    REQUIRE(ires.ok);
    REQUIRE(ires.breps.size() == 1);
    REQUIRE(ires.appearances.size() == 1);

    // 1. Verify warm yellow-green STEP color COLOUR_RGB('', 0.953, 0.996, 0.694)
    const auto& app = ires.appearances[0];
    CHECK(app.color.valid);
    CHECK(std::fabs(app.color.r - 0.953f) < 0.01f);
    CHECK(std::fabs(app.color.g - 0.996f) < 0.01f);
    CHECK(std::fabs(app.color.b - 0.694f) < 0.01f);

    // 2. Tessellate and check per-face area & normal consistency
    SmBrep* brep = ires.breps[0];
    SmTArray<SmFace*> bfaces;
    brep->GetFaces(bfaces);
    REQUIRE(bfaces.GetSize() == 31);

    SmTessellationParams params;
    params.dCurveAngleTolDeg = 12.0;
    params.dSurfaceAngleTolDeg = 12.0;
    SmPolyBrep* poly = nullptr;
    SmTArray<SmTessellationFailure> failures;
    REQUIRE(SmApiTessellate(brep, poly, params, TRUE, &failures, nullptr) == SM_SUCCESS);
    REQUIRE(poly != nullptr);
    CHECK(failures.GetSize() == 0);

    SmTArray<SmPolyFace*> pfaces;
    poly->GetPolyFaces(pfaces);
    std::unordered_map<const SmFace*, double> face_area;
    std::unordered_map<const SmFace*, SmVector3d> face_norm_sum;
    for (ULONG fi = 0; fi < pfaces.GetSize(); ++fi)
    {
        SmPolyFace* pf = pfaces[fi];
        if (!pf || !pf->GetOuterPolyLoop())
            continue;
        SmTArray<SmPolyEdge*> pe;
        pf->GetOuterPolyLoop()->GetPolyEdges(pe);
        if (pe.GetSize() < 3)
            continue;
        const SmFace* of = pf->GetOriginalFace();
        const SmPoint3d p0 = pe[0]->GetStartPolyVertex()->GetPoint();
        for (ULONG k = 1; k + 1 < pe.GetSize(); ++k)
        {
            const SmPoint3d p1 = pe[k]->GetStartPolyVertex()->GetPoint();
            const SmPoint3d p2 = pe[k + 1]->GetStartPolyVertex()->GetPoint();
            const SmVector3d cr = (p1 - p0) * (p2 - p0);
            face_area[of] += 0.5 * cr.Length();
        }
        // Check SmPolyVertex normal for this original face
        SmPolyVertex* pv0 = pe[0]->GetStartPolyVertex();
        const auto& vns = pv0->GetNormalsRef();
        const auto& vfs = pv0->GetFacesRef();
        SmVector3d n = pf->GetNormal(TRUE, FALSE);
        for (ULONG j = 0; j < vfs.GetSize() && j < vns.GetSize(); ++j)
        {
            if (vfs[j] == static_cast<const SmTopology*>(of))
            {
                n = vns[j];
                break;
            }
        }
        face_norm_sum[of] += n;
    }

    const double area7 = face_area[bfaces[7]];
    SmVector3d n7 = face_norm_sum[bfaces[7]];
    SmVector3d n20 = face_norm_sum[bfaces[20]];
    if (n7.Length() > 1e-9) n7.Unitize();
    if (n20.Length() > 1e-9) n20.Unitize();
    std::printf("  [SampleSpar] color=(%.3f,%.3f,%.3f) face[7] area=%.1f n7=(%.2f,%.2f,%.2f) n20=(%.2f,%.2f,%.2f) dot=%.3f\n",
                app.color.r, app.color.g, app.color.b, area7,
                n7.x, n7.y, n7.z, n20.x, n20.y, n20.z, n7.Dot(n20));
    std::fflush(stdout);

    // face[7] is a ~884 x ~390 mm trapezoid (~345,000 mm^2); bowtie bug gave ~535,044 mm^2
    CHECK(area7 > 300000.0);
    CHECK(area7 < 400000.0);
    // Middle top web (face[7]) and side top web (face[20]) must face the same direction
    CHECK(n7.Dot(n20) > 0.9);

    // 3. Verify parsed element names, free curves (ply boundaries & guides), and free points (SP1/SP2)
    CHECK(app.name == "spar|layup tool and plies|spar layup tool");
    CHECK(app.product_name == "spar|layup tool and plies|spar layup tool");
    CHECK(app.face_names.size() == 31);
    REQUIRE(ires.free_points.size() == 2);
    CHECK(ires.free_points[0].product_name == "spar|layup tool and plies|SP1");
    CHECK(ires.free_points[1].product_name == "spar|layup tool and plies|SP2");
    CHECK(ires.free_points[0].color.valid);
    CHECK(ires.free_points[0].color.b > 0.9f);
    CHECK(ires.free_curves.size() > 100);
    bool found_ply = false;
    bool found_guide = false;
    for (const auto& fc : ires.free_curves)
    {
        CHECK(fc.curve != nullptr);
        if (fc.name == "110.1<*90*>")
            found_ply = true;
        if (fc.name == "guide1")
            found_guide = true;
    }
    CHECK(found_ply);
    CHECK(found_guide);
    std::printf("  [SampleSpar] body=\"%s\" free_curves=%zu free_points=%zu (pt0=\"%s\" pt1=\"%s\")\n",
                app.name.c_str(), ires.free_curves.size(), ires.free_points.size(),
                ires.free_points[0].name.c_str(), ires.free_points[1].name.c_str());
    std::fflush(stdout);

    poly->SetOKBackPtrs(FALSE);
    delete poly;
    for (auto* b : ires.breps)
        delete b;
    for (auto& fc : ires.free_curves)
        delete fc.curve;
#endif
}

TEST_CASE("KR480_R3330_MT regression: seams, units, tessellation, and trimmed arcs")
{
#ifdef STEP_MODELS_DIR
    const fs::path p = fs::path(STEP_MODELS_DIR) / "KR480_R3330_MT.stp";
    if (!fs::exists(p))
        return;

    const auto t0 = std::chrono::steady_clock::now();
    auto ires = smlib_step::ReadStepFile(p);
    const auto t1 = std::chrono::steady_clock::now();
    REQUIRE(ires.ok);
    for (const auto& w : ires.warnings)
        std::printf("  [KR480 warn] %s\n", w.c_str());

    SmTessellationParams params;
    params.dCurveAngleTolDeg = 12.0;
    params.dSurfaceAngleTolDeg = 12.0;

    size_t total_faces = 0;
    size_t total_failed = 0;
    size_t total_tris = 0;
    std::unordered_map<int, size_t> fail_by_type;
    size_t printed_fails = 0;
    for (size_t bi = 0; bi < ires.breps.size(); ++bi)
    {
        SmBrep* b = ires.breps[bi];
        SmTArray<SmFace*> bf;
        b->GetFaces(bf);
        total_faces += bf.GetSize();

        SmTArray<SmTessellationFailure> failures;
        SmPolyBrep* poly = nullptr;
        if (SmApiTessellate(b, poly, params, TRUE, &failures, nullptr) == SM_SUCCESS && poly)
        {
            if (failures.GetSize() > 0)
            {
                auto is_seam_dir = [](SmSurfParamType p) {
                    return p == SM_SP_U || p == SM_SP_V || p == SM_SP_BOTH;
                };
                std::vector<SmFace*> to_split;
                for (ULONG fi = 0; fi < failures.GetSize(); ++fi)
                {
                    const ULONG fidx = failures[fi].lFaceIndex;
                    if (fidx < bf.GetSize() && bf[fidx])
                        to_split.push_back(bf[fidx]);
                }
                bool did_split = false;
                if (!to_split.empty())
                {
                    SmTemporaryChangeValue<SmBoolean> editing(b->m_bEditingEnabled, TRUE);
                    for (SmFace* ff : to_split)
                    {
                        SmCurveClassification cu, cv;
                        SmSurfParamType crossed = SM_SP_NEITHER, missing = SM_SP_NEITHER, near = SM_SP_NEITHER;
                        ff->HasSeamProblem(cu, cv, crossed, missing, near, FALSE);
                        if (is_seam_dir(crossed) || is_seam_dir(missing))
                        {
                            if (ff->SplitAtSeam(cu, cv, crossed, missing, near) == SM_SUCCESS)
                                did_split = true;
                        }
                    }
                }
                if (did_split)
                {
                    poly->SetOKBackPtrs(FALSE);
                    delete poly;
                    poly = nullptr;
                    failures.RemoveAll();
                    SmApiTessellate(b, poly, params, TRUE, &failures, nullptr);
                    bf.RemoveAll();
                    b->GetFaces(bf);
                }
                if (failures.GetSize() > 0)
                {
                    SmApiHealBrep(b);
                    if (poly)
                    {
                        poly->SetOKBackPtrs(FALSE);
                        delete poly;
                        poly = nullptr;
                    }
                    failures.RemoveAll();
                    SmApiTessellate(b, poly, params, TRUE, &failures, nullptr);
                    bf.RemoveAll();
                    b->GetFaces(bf);
                    if (failures.GetSize() > 0)
                    {
                        bool did_split2 = false;
                        {
                            SmTemporaryChangeValue<SmBoolean> editing(b->m_bEditingEnabled, TRUE);
                            for (ULONG fi = 0; fi < failures.GetSize(); ++fi)
                            {
                                const ULONG fidx = failures[fi].lFaceIndex;
                                SmFace* ff = (fidx < bf.GetSize()) ? bf[fidx] : nullptr;
                                if (!ff) continue;
                                SmCurveClassification cu, cv;
                                SmSurfParamType crossed = SM_SP_NEITHER, missing = SM_SP_NEITHER, near = SM_SP_NEITHER;
                                ff->HasSeamProblem(cu, cv, crossed, missing, near, FALSE);
                                if (is_seam_dir(crossed) || is_seam_dir(missing))
                                {
                                    if (ff->SplitAtSeam(cu, cv, crossed, missing, near) == SM_SUCCESS)
                                        did_split2 = true;
                                }
                            }
                        }
                        if (did_split2)
                        {
                            if (poly)
                            {
                                poly->SetOKBackPtrs(FALSE);
                                delete poly;
                                poly = nullptr;
                            }
                            failures.RemoveAll();
                            SmApiTessellate(b, poly, params, TRUE, &failures, nullptr);
                            bf.RemoveAll();
                            b->GetFaces(bf);
                        }
                    }
                    if (failures.GetSize() > 0)
                    {
                        auto promote_seam_outer = [](SmFaceuse* fu) -> bool {
                            if (!fu) return false;
                            SmTArray<SmLoopuse*> lus;
                            fu->GetLoopuses(lus);
                            auto lu_has_seam = [](SmLoopuse* lu) -> bool {
                                SmTArray<SmEdgeuse*> eus;
                                lu->GetEdgeuses(eus);
                                std::unordered_map<const SmEdge*, int> cnt;
                                for (ULONG ei = 0; ei < eus.GetSize(); ++ei)
                                    if (const SmEdge* e = eus[ei]->GetEdge())
                                        if (++cnt[e] > 1) return true;
                                return false;
                            };
                            if (lus.GetSize() < 2 || lu_has_seam(lus[0])) return false;
                            for (ULONG li = 1; li < lus.GetSize(); ++li)
                            {
                                if (lu_has_seam(lus[li]))
                                {
                                    fu->SetList(lus[li]);
                                    return true;
                                }
                            }
                            return false;
                        };
                        bool did_promote = false;
                        for (ULONG fi = 0; fi < failures.GetSize(); ++fi)
                        {
                            const ULONG fidx = failures[fi].lFaceIndex;
                            SmFace* ff = (fidx < bf.GetSize()) ? bf[fidx] : nullptr;
                            if (!ff) continue;
                            SmFaceuse* fu = ff->GetUpwardFaceuse();
                            if (promote_seam_outer(fu)) did_promote = true;
                            if (fu && fu->GetMate() && promote_seam_outer(fu->GetMate())) did_promote = true;
                        }
                        if (did_promote)
                        {
                            if (poly)
                            {
                                poly->SetOKBackPtrs(FALSE);
                                delete poly;
                                poly = nullptr;
                            }
                            failures.RemoveAll();
                            SmApiTessellate(b, poly, params, TRUE, &failures, nullptr);
                            bf.RemoveAll();
                            b->GetFaces(bf);
                        }
                    }
                }
            }
            if (!poly)
            {
                total_failed += bf.GetSize();
                continue;
            }
            total_failed += failures.GetSize();
            for (ULONG fi = 0; fi < failures.GetSize(); ++fi)
            {
                const ULONG fidx = failures[fi].lFaceIndex;
                const SmFace* ff = (fidx < bf.GetSize()) ? bf[fidx] : nullptr;
                const int stype = (ff && ff->GetSurface()) ? static_cast<int>(ff->GetSurface()->GetType()) : -1;
                ++fail_by_type[stype];
                if (printed_fails < 30 && ff)
                {
                    SmTArray<SmLoop*> fl;
                    ff->GetLoops(fl);
                    SmCurveClassification cu, cv;
                    SmSurfParamType crossed = SM_SP_UNKNOWN, missing = SM_SP_UNKNOWN, near = SM_SP_UNKNOWN;
                    const_cast<SmFace*>(ff)->HasSeamProblem(cu, cv, crossed, missing, near, FALSE);
                    std::printf("  [KR480 fail] b=%zu f=%lu type=%d stage=%d status=%d loops=%lu crossed=%d missing=%d near=%d\n",
                                bi, static_cast<unsigned long>(fidx), stype,
                                static_cast<int>(failures[fi].eStage),
                                static_cast<int>(failures[fi].eStatus),
                                static_cast<unsigned long>(fl.GetSize()),
                                static_cast<int>(crossed), static_cast<int>(missing), static_cast<int>(near));
                    std::unordered_map<const SmVertex*, int> v_loops;
                    for (ULONG li = 0; li < fl.GetSize(); ++li)
                    {
                        SmTArray<SmEdgeuse*> eus;
                        fl[li]->GetEdgeuses(eus);
                        std::unordered_map<const SmEdge*, int> e_cnt;
                        for (ULONG ei = 0; ei < eus.GetSize(); ++ei)
                        {
                            if (const SmEdge* e = eus[ei]->GetEdge())
                            {
                                e_cnt[e] += 1;
                                if (const SmVertex* v = e->GetStartVertex()) v_loops[v] += 1;
                                if (const SmVertex* v = e->GetEndVertex()) v_loops[v] += 1;
                            }
                        }
                        int seam_edges = 0;
                        for (const auto& [e, c] : e_cnt) if (c > 1) ++seam_edges;
                        std::printf("    loop[%lu]: eus=%lu is_outer=%d seam_edges=%d\n",
                                    static_cast<unsigned long>(li), static_cast<unsigned long>(eus.GetSize()),
                                    static_cast<int>(fl[li]->IsOuterLoop()), seam_edges);
                    }
                    int shared_v = 0;
                    for (const auto& [v, c] : v_loops) if (c > 2) ++shared_v;
                    std::printf("    shared_v_approx=%d\n", shared_v);
                    ++printed_fails;
                }
            }
            SmTArray<SmPolyFace*> pfs;
            poly->GetPolyFaces(pfs);
            for (ULONG i = 0; i < pfs.GetSize(); ++i)
            {
                if (!pfs[i] || !pfs[i]->GetOuterPolyLoop())
                    continue;
                SmTArray<SmPolyEdge*> pe;
                pfs[i]->GetOuterPolyLoop()->GetPolyEdges(pe);
                if (pe.GetSize() >= 3)
                    total_tris += (pe.GetSize() - 2);
            }
            poly->SetOKBackPtrs(FALSE);
            delete poly;
        }
        else
        {
            total_failed += bf.GetSize();
        }
    }
    const auto t2 = std::chrono::steady_clock::now();
    const double import_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    const double tess_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();

    // Verify TRIMMED_CURVE arcs in GEOMETRIC_CURVE_SET are partial arcs (not 360-deg full circles)
    size_t partial_arcs = 0;
    for (const auto& fc : ires.free_curves)
    {
        if (fc.curve && fc.curve->GetType() == SmCircle_TYPE)
        {
            const SmExtent1d ivl = fc.curve->GetNaturalInterval();
            if (ivl.GetLength() < 359.0)
                ++partial_arcs;
        }
    }
    std::printf("  [KR480] import=%.1f ms tess=%.1f ms breps=%zu faces=%zu failed_faces=%zu tris=%zu warnings=%zu free_curves=%zu partial_arcs=%zu\n",
                import_ms, tess_ms, ires.breps.size(), total_faces, total_failed, total_tris,
                ires.warnings.size(), ires.free_curves.size(), partial_arcs);
    if (!fail_by_type.empty())
    {
        std::printf("  [KR480] failed_by_surface_type:");
        for (const auto& [st, cnt] : fail_by_type)
            std::printf(" type(%d)=%zu", st, cnt);
        std::printf("\n");
    }
    std::fflush(stdout);

    CHECK(ires.warnings.empty());
    CHECK(total_failed == 0);
    CHECK(partial_arcs > 0);

    for (auto* b : ires.breps)
        delete b;
    for (auto& fc : ires.free_curves)
        delete fc.curve;
#endif
}

TEST_CASE("SamplePanel open-shell regression (default heal=true skips open shells)")
{
#ifdef STEP_MODELS_DIR
    const fs::path p = fs::path(STEP_MODELS_DIR) / "SamplePanel.stp";
    if (!fs::exists(p))
        return;

    auto ires = smlib_step::ReadStepFile(p);
    REQUIRE(ires.ok);
    REQUIRE(ires.breps.size() == 2);

    SmTessellationParams params;
    params.dCurveAngleTolDeg = 12.0;
    params.dSurfaceAngleTolDeg = 12.0;
    size_t total_f = 0, total_fail = 0, total_tri = 0;
    for (size_t bi = 0; bi < ires.breps.size(); ++bi)
    {
        SmBrep* b = ires.breps[bi];
        SmTArray<SmFace*> bf;
        b->GetFaces(bf);
        SmTArray<SmTessellationFailure> failures;
        SmPolyBrep* poly = nullptr;
        REQUIRE(SmApiTessellate(b, poly, params, TRUE, &failures, nullptr) == SM_SUCCESS);
        REQUIRE(poly != nullptr);
        size_t tris = 0;
        SmTArray<SmPolyFace*> pfs;
        poly->GetPolyFaces(pfs);
        for (ULONG i = 0; i < pfs.GetSize(); ++i)
        {
            if (!pfs[i] || !pfs[i]->GetOuterPolyLoop()) continue;
            SmTArray<SmPolyEdge*> pe;
            pfs[i]->GetOuterPolyLoop()->GetPolyEdges(pe);
            if (pe.GetSize() >= 3) tris += (pe.GetSize() - 2);
        }
        poly->SetOKBackPtrs(FALSE);
        delete poly;
        total_f += bf.GetSize();
        total_fail += failures.GetSize();
        total_tri += tris;
    }
    std::printf("  [SamplePanel] F=%zu fail=%zu tris=%zu warn=%zu\n",
                total_f, total_fail, total_tri, ires.warnings.size());
    CHECK(total_f == 87);
    CHECK(total_fail == 0);
    CHECK(total_tri >= 2000);
    CHECK(ires.warnings.empty());
    for (auto* b : ires.breps) delete b;
    for (auto& fc : ires.free_curves) delete fc.curve;
#endif
}

TEST_CASE("Spindle periodic seam regression (all faces seam-free, no cross-diameter tris)")
{
#ifdef STEP_MODELS_DIR
    const fs::path p = fs::path(STEP_MODELS_DIR) / "Spindle.stp";
    if (!fs::exists(p))
        return;

    auto ires = smlib_step::ReadStepFile(p);
    REQUIRE(ires.ok);
    REQUIRE(ires.breps.size() == 1);
    CHECK(ires.warnings.empty());

    SmBrep* b = ires.breps[0];
    SmTArray<SmFace*> bf;
    b->GetFaces(bf);
    REQUIRE(bf.GetSize() == 12);

    for (ULONG i = 0; i < bf.GetSize(); ++i)
    {
        SmFace* f = bf[i];
        REQUIRE(f != nullptr);
        SmCurveClassification cu, cv;
        SmSurfParamType crossed = SM_SP_NEITHER, missing = SM_SP_NEITHER, near = SM_SP_NEITHER;
        f->HasSeamProblem(cu, cv, crossed, missing, near, FALSE);
        CHECK(crossed == SM_SP_NEITHER);
        CHECK(missing == SM_SP_NEITHER);
    }

    SmTessellationParams params;
    params.dCurveAngleTolDeg = 12.0;
    params.dSurfaceAngleTolDeg = 12.0;
    SmTArray<SmTessellationFailure> failures;
    SmPolyBrep* poly = nullptr;
    REQUIRE(SmApiTessellate(b, poly, params, TRUE, &failures, nullptr) == SM_SUCCESS);
    REQUIRE(poly != nullptr);
    CHECK(failures.GetSize() == 0);

    std::unordered_map<const SmFace*, double> max_edge;
    SmTArray<SmPolyFace*> pfs;
    poly->GetPolyFaces(pfs);
    for (ULONG i = 0; i < pfs.GetSize(); ++i)
    {
        SmPolyFace* pf = pfs[i];
        if (!pf || !pf->GetOuterPolyLoop()) continue;
        const SmFace* orig = pf->GetOriginalFace();
        SmTArray<SmPolyEdge*> pe;
        pf->GetOuterPolyLoop()->GetPolyEdges(pe);
        if (pe.GetSize() < 3) continue;
        std::vector<SmPoint3d> pts;
        for (ULONG k = 0; k < pe.GetSize(); ++k)
        {
            if (pe[k] && pe[k]->GetStartPolyVertex())
                pts.push_back(pe[k]->GetStartPolyVertex()->GetPoint());
        }
        for (size_t k = 0; k < pts.size(); ++k)
        {
            const double el = (pts[(k + 1) % pts.size()] - pts[k]).Length();
            max_edge[orig] = std::max(max_edge[orig], el);
        }
    }
    for (ULONG i = 0; i < bf.GetSize(); ++i)
    {
        SmFace* f = bf[i];
        SmSurface* s = f->GetSurface();
        if (s && s->GetType() == SmTorus_TYPE)
            CHECK(max_edge[f] < 400.0);
    }
    poly->SetOKBackPtrs(FALSE);
    delete poly;

    for (auto* br : ires.breps) delete br;
    for (auto& fc : ires.free_curves) delete fc.curve;
#endif
}
