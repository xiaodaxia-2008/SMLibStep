// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <doctest/doctest.h>

#include <smlib_step/smlib_step.h>

#include <SmApiGeneral.h>
#include <SmApiQueries.h>
#include <SmBrep.h>
#include <SmBrepData.h>
#include <SmContext.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

namespace smlib_step_test
{

namespace fs = std::filesystem;

inline SmContext* GetCtx()
{
    static SmContext* s_ctx = []() {
        SmApiCreateContext();
        return SmApiGetOrCreateContext();
    }();
    return s_ctx;
}

struct BrepStats
{
    int faces = 0;
    int edges = 0;
    int vertices = 0;
    double volume = 0.0;
};

inline BrepStats GetStats(SmBrep* brep, bool computeVolume = true)
{
    BrepStats st;
    if (!brep)
        return st;
    SmBrepData data;
    SmTArray<SmAttribute*> attrs;
    if (data.FromBrep(*brep, attrs) == SM_SUCCESS)
    {
        st.faces = static_cast<int>(data.m_vFaces.GetSize());
        st.edges = static_cast<int>(data.m_vEdges.GetSize());
        st.vertices = static_cast<int>(data.m_vVertices.GetSize());
        if (computeVolume && data.m_bManifold == TRUE)
        {
            double vol = 0.0;
            if (SmApiBrepComputeVolume(brep, 1e-4, vol) == SM_SUCCESS)
                st.volume = vol;
        }
    }
    return st;
}

inline std::vector<fs::path> CollectStepFiles(const fs::path& root, bool recursive)
{
    std::vector<fs::path> files;
    if (!fs::exists(root))
        return files;

    auto maybeAdd = [&](const fs::directory_entry& e) {
        if (!e.is_regular_file())
            return;
        std::string ext = e.path().extension().string();
        for (char& c : ext)
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (ext == ".stp" || ext == ".step")
            files.push_back(e.path());
    };

    if (recursive)
    {
        for (const auto& e : fs::recursive_directory_iterator(root))
            maybeAdd(e);
    }
    else
    {
        for (const auto& e : fs::directory_iterator(root))
            maybeAdd(e);
    }
    std::sort(files.begin(), files.end());
    return files;
}

inline void CheckRoundTrip(const char* name, SmBrep* src, double expectedVol,
                           double maxVolErrPct = 0.1, bool checkVol = true)
{
    REQUIRE(src != nullptr);
    SmContext* ctx = GetCtx();
    REQUIRE(ctx != nullptr);

    const BrepStats srcStats = GetStats(src, true);

    smlib_step::ExportOptions eopts;
    eopts.name = name;
    auto eres = smlib_step::WriteStepString(src, eopts, ctx);
    INFO(name, " export error: ", eres.error);
    REQUIRE(eres.ok);

    smlib_step::ImportOptions iopts;
    iopts.heal = true;
    iopts.rebuild_uv_trim_curves = true;
    auto ires = smlib_step::ReadStepString(eres.content, iopts, ctx);
    INFO(name, " import error: ", ires.error);
    REQUIRE(ires.ok);
    REQUIRE(!ires.breps.empty());

    const BrepStats dstStats = GetStats(ires.breps[0], true);
    CHECK(dstStats.faces == srcStats.faces);
    CHECK(dstStats.edges == srcStats.edges);
    CHECK(dstStats.vertices == srcStats.vertices);

    const double volErrPct = (expectedVol > 1e-9)
        ? (std::fabs(dstStats.volume - expectedVol) / expectedVol) * 100.0
        : 0.0;
    std::printf("[RT] %-10s F:%d->%d E:%d->%d V:%d->%d Vol:%.3f->%.3f (err=%.4f%%) Ent:%zu\n",
                name, srcStats.faces, dstStats.faces, srcStats.edges, dstStats.edges,
                srcStats.vertices, dstStats.vertices, srcStats.volume, dstStats.volume,
                volErrPct, eres.entity_count);
    std::fflush(stdout);

    if (checkVol)
        CHECK(volErrPct <= maxVolErrPct);

    for (auto* b : ires.breps)
        delete b;
}

} // namespace smlib_step_test
