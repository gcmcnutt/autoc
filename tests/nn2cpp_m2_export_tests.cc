#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "autoc/eval/embedded_virtual_target.h"
#include "autoc/eval/source_dmp_loader.h"
#include "autoc/nn/evaluator.h"
#include "autoc/nn/nn_inputs.h"
#include "autoc/nn/serialization.h"

namespace fs = std::filesystem;
using namespace autoc::eval;

namespace {

SourceScenarioTrajectory makeTraj(int idx, int pathSlot, int windIdx,
                                  uint64_t scenarioSeed, int nTicks,
                                  const gp_vec3& originOffset = gp_vec3::Zero()) {
    SourceScenarioTrajectory tr{};
    tr.sourceScenarioIndex = idx;
    tr.variation.pathVariantIndex = pathSlot;
    tr.variation.windVariantIndex = windIdx;
    tr.variation.scenarioSeed = scenarioSeed;
    tr.samples.reserve(nTicks);
    for (int k = 0; k < nTicks; ++k) {
        SourceTickSample s{};
        s.simTimeMsec = static_cast<double>(k * SIM_TIME_STEP_MSEC);
        const gp_scalar t = static_cast<gp_scalar>(k) * static_cast<gp_scalar>(0.05);
        s.position = originOffset + gp_vec3(t * static_cast<gp_scalar>(14.0),
                                            std::sin(t) * static_cast<gp_scalar>(5.0),
                                            -static_cast<gp_scalar>(1.5) * std::cos(t));
        const gp_scalar yaw = static_cast<gp_scalar>(0.1) * t;
        const gp_scalar roll = static_cast<gp_scalar>(0.3) * std::sin(t);
        s.orientation = (gp_quat(Eigen::AngleAxis<gp_scalar>(yaw, gp_vec3::UnitZ())) *
                         gp_quat(Eigen::AngleAxis<gp_scalar>(roll, gp_vec3::UnitX()))).normalized();
        s.velocity = gp_vec3(static_cast<gp_scalar>(14.0), static_cast<gp_scalar>(0.0), static_cast<gp_scalar>(0.0));
        tr.samples.push_back(s);
    }
    return tr;
}

NNGenome makeValidGenome(int inputCount, int outputCount, uint64_t sig) {
    NNGenome g;
    g.topology = {inputCount, 32, 16, outputCount};
    g.recurrent = {0, 0, 1, 0};
    g.weights.assign(nn_weight_count(g.topology, g.recurrent), 0.01f);
    g.fitness = -12345.0;
    g.generation = 800;
    g.mutation_sigma = 0.05f;
    g.variation_scale = 1.0f;
    g.source = "test-genome";
    g.layout_signature = sig;
    return g;
}

void writeFileBytes(const fs::path& p, const std::vector<uint8_t>& bytes) {
    std::ofstream ofs(p, std::ios::binary);
    ASSERT_TRUE(ofs.is_open()) << p;
    ofs.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
}

int runCommand(const std::string& cmd) {
    int rc = std::system(cmd.c_str());
    return WIFEXITED(rc) ? WEXITSTATUS(rc) : -1;
}

}  // namespace

TEST(Nn2CppM2Export, PackedTargetSampleRoundTripAccuracy) {
    const std::vector<gp_vec3> positions = {
        gp_vec3(0.0, 0.0, 0.0),
        gp_vec3(12.345, -47.891, -18.250),
        gp_vec3(-68.999, 69.123, 29.456),
        gp_vec3(249.5, -249.5, 100.25),
    };
    const std::vector<gp_quat> quats = {
        gp_quat::Identity(),
        gp_quat(Eigen::AngleAxis<gp_scalar>(static_cast<gp_scalar>(0.7), gp_vec3::UnitX())).normalized(),
        (gp_quat(Eigen::AngleAxis<gp_scalar>(static_cast<gp_scalar>(2.1), gp_vec3::UnitZ())) *
         gp_quat(Eigen::AngleAxis<gp_scalar>(static_cast<gp_scalar>(-0.45), gp_vec3::UnitY())) *
         gp_quat(Eigen::AngleAxis<gp_scalar>(static_cast<gp_scalar>(1.2), gp_vec3::UnitX()))).normalized(),
        gp_quat(Eigen::AngleAxis<gp_scalar>(static_cast<gp_scalar>(3.14159), gp_vec3::UnitX())).normalized(),
    };

    for (size_t i = 0; i < positions.size(); ++i) {
        PackedTargetSample packed{};
        ASSERT_TRUE(packTargetSample(positions[i], quats[i], packed));
        const SourceTickSample unpacked = unpackTargetSample(packed, 150.0);
        const gp_vec3 dpos = unpacked.position - positions[i];
        EXPECT_LE(std::abs(dpos.x()), static_cast<gp_scalar>(0.0040));  // half LSB = 3.9 mm <= 7.8 mm
        EXPECT_LE(std::abs(dpos.y()), static_cast<gp_scalar>(0.0040));
        EXPECT_LE(std::abs(dpos.z()), static_cast<gp_scalar>(0.0040));
        EXPECT_NEAR(unpacked.orientation.norm(), static_cast<gp_scalar>(1.0), static_cast<gp_scalar>(1e-5));
        // Hamilton q and -q represent identical rotation: |dot| >= 1 - 1e-8 => angular diff <= 1e-4
        const gp_scalar dot = std::abs(quats[i].coeffs().dot(unpacked.orientation.coeffs()));
        EXPECT_GE(dot, static_cast<gp_scalar>(1.0 - 1e-7));
        const gp_scalar angErr = static_cast<gp_scalar>(2.0) * std::acos(std::min(static_cast<gp_scalar>(1.0), dot));
        EXPECT_LE(angErr, static_cast<gp_scalar>(1e-4));
    }

    // Out-of-range coordinate (> 250 m) must fail loudly.
    PackedTargetSample bad{};
    EXPECT_FALSE(packTargetSample(gp_vec3(255.0, 0.0, 0.0), gp_quat::Identity(), bad));
}

TEST(Nn2CppM2Export, DeterministicLowestWindAutoSelectionAndExplicitOverride) {
    // Pick two deterministic seeds whose realized wind speeds are strictly ordered (lowSeed < highSeed).
    uint64_t lowSeed = 1, highSeed = 2;
    gp_scalar lowW = computeScenarioWindSpeedMps(1, 0.0, 7.0);
    gp_scalar highW = lowW;
    for (uint64_t s = 1; s < 500; ++s) {
        const gp_scalar w = computeScenarioWindSpeedMps(s, 0.0, 7.0);
        if (w < lowW) { lowW = w; lowSeed = s; }
        if (w > highW) { highW = w; highSeed = s; }
    }
    ASSERT_LT(lowW, highW);

    std::vector<SourceScenarioTrajectory> lib;
    // Build 6 slots × 3 wind candidates; include a short/truncated lowest-wind crash that must be skipped,
    // plus a tie-break pair (same lowSeed) to verify smallest sourceScenarioIndex wins, and preserve non-zero origin verbatim.
    for (int slot = 0; slot < kEmbeddedVirtualTargetCount; ++slot) {
        // Short crashed candidate with lowest wind (must be rejected because < 90% of slot_max_ticks)
        lib.push_back(makeTraj(slot * 10 + 0, slot, 0, lowSeed, 100));
        // Higher-wind full-length
        lib.push_back(makeTraj(slot * 10 + 1, slot, 1, highSeed, 400));
        // Lowest-wind full-length (tie-break: index slot*10+2 vs slot*10+3 -> slot*10+2 must win)
        lib.push_back(makeTraj(slot * 10 + 3, slot, 3, lowSeed, 380, gp_vec3(5.0, -3.0, 2.0)));
        lib.push_back(makeTraj(slot * 10 + 2, slot, 2, lowSeed, 390, gp_vec3(7.5, -2.25, 1.5)));
    }

    std::array<const SourceScenarioTrajectory*, kEmbeddedVirtualTargetCount> sel{};
    std::string err;
    ASSERT_TRUE(selectEmbeddedVirtualTargets(lib, {}, sel, err)) << err;
    for (int slot = 0; slot < kEmbeddedVirtualTargetCount; ++slot) {
        ASSERT_NE(sel[slot], nullptr);
        EXPECT_EQ(sel[slot]->sourceScenarioIndex, slot * 10 + 2);
        // Recorded positions preserved verbatim (not shifted to zero)
        EXPECT_NEAR(sel[slot]->samples[0].position.x(), static_cast<gp_scalar>(7.5), static_cast<gp_scalar>(1e-5));
        EXPECT_NEAR(sel[slot]->samples[0].position.y(), static_cast<gp_scalar>(-2.25), static_cast<gp_scalar>(1e-5));
    }

    // Explicit --scenarios override picks exact indices.
    const std::vector<int> explicitIdx = {1, 13, 21, 33, 41, 53};
    ASSERT_TRUE(selectEmbeddedVirtualTargets(lib, explicitIdx, sel, err)) << err;
    for (int slot = 0; slot < kEmbeddedVirtualTargetCount; ++slot) {
        EXPECT_EQ(sel[slot]->sourceScenarioIndex, explicitIdx[slot]);
    }

    // Missing index fails loudly.
    EXPECT_FALSE(selectEmbeddedVirtualTargets(lib, {1, 13, 999, 33, 41, 53}, sel, err));
    EXPECT_NE(err.find("999"), std::string::npos);

    // Missing course slot in auto-selection fails loudly.
    std::vector<SourceScenarioTrajectory> missingSlot;
    for (const auto& tr : lib) {
        if (tr.variation.pathVariantIndex != 4) missingSlot.push_back(tr);
    }
    EXPECT_FALSE(selectEmbeddedVirtualTargets(missingSlot, {}, sel, err));
    EXPECT_NE(err.find("slot 4"), std::string::npos);
}

TEST(Nn2CppM2Export, CliValidationAndEndToEndM2Codegen) {
    const fs::path tmpDir = fs::temp_directory_path() / "autoc_nn2cpp_m2_export_tests";
    fs::create_directories(tmpDir);

    // Write valid M1 & M2 NN01 genomes and a valid 6-slot .srctraj.zst library.
    const NNGenome m1Genome = makeValidGenome(NN_INPUT_COUNT, NN_OUTPUT_COUNT, kNNInputLayoutSignature);
    const NNGenome m2Genome = makeValidGenome(TRACKER_NN_INPUT_COUNT, TRACKER_NN_OUTPUT_COUNT, kTrackerInputLayoutSignature);
    std::vector<uint8_t> m1Bytes, m2Bytes;
    ASSERT_TRUE(nn_serialize(m1Genome, m1Bytes));
    ASSERT_TRUE(nn_serialize(m2Genome, m2Bytes));
    const fs::path m1Path = tmpDir / "m1.dat";
    const fs::path m2Path = tmpDir / "m2.dat";
    writeFileBytes(m1Path, m1Bytes);
    writeFileBytes(m2Path, m2Bytes);

    uint64_t lowSeed = 1, highSeed = 2;
    gp_scalar lowW = computeScenarioWindSpeedMps(1, 0.0, 7.0);
    gp_scalar highW = lowW;
    for (uint64_t s = 1; s < 500; ++s) {
        const gp_scalar w = computeScenarioWindSpeedMps(s, 0.0, 7.0);
        if (w < lowW) { lowW = w; lowSeed = s; }
        if (w > highW) { highW = w; highSeed = s; }
    }
    ASSERT_LT(lowW, highW);

    SourceTrajectoryLibrary lib;
    lib.effectiveMasterSeed = 123456;
    lib.sourceRunKey = "unit-test/gen9200.srctraj.zst";
    for (int slot = 0; slot < kEmbeddedVirtualTargetCount; ++slot) {
        lib.trajectories.push_back(makeTraj(slot * 49 + 5, slot, 5, highSeed, 120));
        lib.trajectories.push_back(makeTraj(slot * 49 + 1, slot, 1, lowSeed, 120));
    }
    const fs::path srcPath = tmpDir / "test_lib.srctraj.zst";
    saveSourceTrajectoryLibraryFile(srcPath.string(), lib);

    const std::string bin = NN2CPP_BIN;
    const std::string m1Ini = std::string(AUTOC_SOURCE_DIR) + "/autoc.ini";
    const std::string m2Ini = std::string(AUTOC_SOURCE_DIR) + "/autoc-tracker.ini";
    const fs::path outCpp = tmpDir / "nn_program_m2_test.cpp";

    // 1. Invalid --mode must fail loudly.
    EXPECT_NE(0, runCommand(bin + " --mode bogus -w " + m2Path.string() + " -i " + m2Ini +
                            " -o " + outCpp.string() + " >/dev/null 2>&1"));

    // 2. --mode m1 with --source must fail loudly.
    EXPECT_NE(0, runCommand(bin + " --mode m1 -w " + m1Path.string() + " -i " + m1Ini +
                            " --source " + srcPath.string() + " -o " + outCpp.string() + " >/dev/null 2>&1"));

    // 3. --mode m2 with M1 genome must fail loudly (width/layout mismatch).
    EXPECT_NE(0, runCommand(bin + " --mode m2 -w " + m1Path.string() + " -i " + m2Ini +
                            " --source " + srcPath.string() + " -o " + outCpp.string() + " >/dev/null 2>&1"));

    // 4. --mode m2 with M1 ini (Mode != tracker) must fail loudly.
    EXPECT_NE(0, runCommand(bin + " --mode m2 -w " + m2Path.string() + " -i " + m1Ini +
                            " --source " + srcPath.string() + " -o " + outCpp.string() + " >/dev/null 2>&1"));

    // 5. Valid --mode m2 invocation must succeed and emit required M2 symbols & provenance.
    const fs::path logPath = tmpDir / "m2_export.log";
    ASSERT_EQ(0, runCommand(bin + " --mode m2 -w " + m2Path.string() + " -i " + m2Ini +
                            " --source " + srcPath.string() + " -o " + outCpp.string() +
                            " > " + logPath.string() + " 2>&1"));

    std::ifstream ifs(outCpp);
    ASSERT_TRUE(ifs.is_open());
    const std::string emitted((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    EXPECT_NE(emitted.find("generatedNNProgramM2"), std::string::npos);
    EXPECT_NE(emitted.find("generatedM2VirtualTargets"), std::string::npos);
    EXPECT_NE(emitted.find("generatedM2SourceLibraryId"), std::string::npos);
    EXPECT_NE(emitted.find("generatedM2SourceRunKey"), std::string::npos);
    EXPECT_NE(emitted.find("generatedNNProgramTickRuleConfig"), std::string::npos);
    EXPECT_NE(emitted.find("generatedNNProgramCrashHullRadiusM"), std::string::npos);
    EXPECT_NE(emitted.find("kTrackerInputLayoutSignature"), std::string::npos);

    // Check stdout provenance table lists all 6 lowest-wind scenario indices (slot*49 + 1).
    std::ifstream logIfs(logPath);
    const std::string logStr((std::istreambuf_iterator<char>(logIfs)), std::istreambuf_iterator<char>());
    EXPECT_NE(logStr.find("source_library_id"), std::string::npos);
    for (int slot = 0; slot < kEmbeddedVirtualTargetCount; ++slot) {
        EXPECT_NE(logStr.find(std::to_string(slot * 49 + 1)), std::string::npos) << "missing slot " << slot;
    }

    fs::remove_all(tmpDir);
}
