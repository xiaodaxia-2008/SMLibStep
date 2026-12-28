// SPDX-License-Identifier: Apache-2.0
#include "test_helpers.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace fs = std::filesystem;
using smlib_step_test::CollectStepFiles;
using smlib_step_test::GetCtx;
using smlib_step_test::GetStats;

namespace
{

int ReadEnvInt(const char* name, int fallback)
{
    const char* v = std::getenv(name);
    if (!v || !*v)
        return fallback;
    char* end = nullptr;
    const long parsed = std::strtol(v, &end, 10);
    return (end != v) ? static_cast<int>(parsed) : fallback;
}

} // namespace

TEST_CASE("step.parts repository models")
{
#ifdef STEP_PARTS_DIR
    const fs::path dir = STEP_PARTS_DIR;
    const auto allFiles = CollectStepFiles(dir, true);
    REQUIRE(!allFiles.empty());

    int shardCount = ReadEnvInt("SMLIB_STEP_SHARD_COUNT", 1);
    int shardIndex = ReadEnvInt("SMLIB_STEP_SHARD_INDEX", 0);
    if (shardCount < 1)
        shardCount = 1;
    if (shardIndex < 0 || shardIndex >= shardCount)
        shardIndex = 0;

    std::vector<fs::path> files;
    files.reserve(allFiles.size() / static_cast<size_t>(shardCount) + 1);
    for (size_t i = 0; i < allFiles.size(); ++i)
    {
        if (static_cast<int>(i % static_cast<size_t>(shardCount)) == shardIndex)
            files.push_back(allFiles[i]);
    }

    std::printf("\n=== step.parts shard %d/%d (%zu / %zu files) ===\n",
                shardIndex + 1, shardCount, files.size(), allFiles.size());
    std::fflush(stdout);

    SmContext* ctx = GetCtx();
    int passed = 0;
    int failed = 0;
    int reExpOk = 0;

    const auto suiteStart = std::chrono::steady_clock::now();
    constexpr size_t kProgressInterval = 50;

    for (size_t idx = 0; idx < files.size(); ++idx)
    {
        const auto& p = files[idx];
        smlib_step::ImportOptions iopts;
        iopts.heal = false;
        iopts.rebuild_uv_trim_curves = true;
        auto ires = smlib_step::ReadStepFile(p, iopts, ctx);

        for (auto* b : ires.breps)
            (void)GetStats(b, false);

        bool expOk = false;
        if (ires.ok && !ires.breps.empty())
        {
            smlib_step::ExportOptions eopts;
            eopts.name = p.stem().string();
            auto eres = smlib_step::WriteStepString(ires.breps[0], eopts, ctx);
            expOk = eres.ok;
        }

        if (ires.ok)
            ++passed;
        else
            ++failed;
        if (expOk)
            ++reExpOk;

        for (auto* b : ires.breps)
            delete b;

        const size_t done = idx + 1;
        const bool showProgress = (done == 1) || (done % kProgressInterval == 0) || (done == files.size());
        if (!ires.ok)
        {
            std::printf("  [FAIL] [S%d %zu/%zu] %s | %s\n",
                        shardIndex + 1, done, files.size(),
                        fs::relative(p, dir).generic_string().c_str(),
                        ires.error.c_str());
            std::fflush(stdout);
        }
        else if (showProgress)
        {
            const double elapsedSec = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - suiteStart).count();
            const double pct = (static_cast<double>(done) / static_cast<double>(files.size())) * 100.0;
            const double rate = (elapsedSec > 1e-6) ? (static_cast<double>(done) / elapsedSec) : 0.0;
            const double etaSec = (rate > 1e-6) ? (static_cast<double>(files.size() - done) / rate) : 0.0;
            std::printf("  [S%d %5zu/%zu | %5.1f%%] PASS:%d FAIL:%d ReExp:%d | %.1f files/s | ETA %.1fs\n",
                        shardIndex + 1, done, files.size(), pct, passed, failed, reExpOk, rate, etaSec);
            std::fflush(stdout);
        }
    }

    const double totalSec = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - suiteStart).count();
    std::printf("=== shard %d/%d done: %d/%zu passed (%d failed, %d re-exported) in %.2fs ===\n",
                shardIndex + 1, shardCount, passed, files.size(), failed, reExpOk, totalSec);
    std::fflush(stdout);
    CHECK(passed > 0);
#endif
}
