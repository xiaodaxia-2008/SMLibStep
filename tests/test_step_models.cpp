// SPDX-License-Identifier: Apache-2.0
#include "test_helpers.h"

#include <chrono>
#include <cstdio>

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
