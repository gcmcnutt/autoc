#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <array>
#include <filesystem>
#include <getopt.h>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <chrono>
#include <ctime>
#include <algorithm>

#include <aws/core/Aws.h>

#include "autoc/nn/serialization.h"
#include "autoc/nn/evaluator.h"
#include "autoc/eval/arena.h"   // 041 P2-3 — BakedArena defaults derive from FlightArena
#include "autoc/eval/cone_constants.h"  // 041 P5-3 — SCORE_GRAD_* needs the cone
#include "autoc/eval/embedded_virtual_target.h"  // 047 FR-018 — M2 packed virtual targets
#include "autoc/eval/signal_model.h"             // 047 FR-018 — PERFECT signal mode validation
#include "autoc/eval/source_dmp_loader.h"        // 047 FR-018 — .srctraj.zst library loader
#include "autoc/util/config.h"          // ...defaults derive from AutocConfig

void printUsage(const char* progName) {
    std::cout << "Usage: " << progName << " [OPTIONS]\n";
    std::cout << "Options:\n";
    std::cout << "  --mode m1|m2         Controller mode (default: m1).\n";
    std::cout << "                       m1 = pathgen flight controller (49-in)\n";
    std::cout << "                       m2 = virtual-target tracker controller (70-in + 6 targets)\n";
    std::cout << "  -i, --ini FILE       Config file the baked constants come from\n";
    std::cout << "                       (default: autoc.ini; --config is an alias). The arena,\n";
    std::cout << "                       cone, and (in m2) camera/airframe/hull config are read\n";
    std::cout << "                       from here and NOWHERE else.\n";
    std::cout << "  -w, --weights FILE   Input NN weight file (required, NN01 format)\n";
    std::cout << "  -o, --output FILE    Output C++ source file (default: nn_program_generated.cpp)\n";
    std::cout << "  -f, --function NAME  Generated function name (default: generatedNNProgram in m1,\n";
    std::cout << "                       generatedNNProgramM2 in m2)\n";
    std::cout << "  --source PATH_OR_KEY (m2 only) Local path or S3 URI/key to M1 .srctraj.zst\n";
    std::cout << "                       (falls back to TrackerSourceRun in -i if omitted)\n";
    std::cout << "  --scenarios s0..s5   (m2 only) Explicit 6 comma-separated sourceScenarioIndex IDs\n";
    std::cout << "  -p, --portable       (m1 only) Emit table-driven nn_forward form for analytics\n";
    std::cout << "  --help               Show this help message\n";
    std::cout << "\n";
    std::cout << "Examples:\n";
    std::cout << "  " << progName << " -w nn_weights.dat -i autoc.ini -o xiao/src/generated/nn_program_generated.cpp\n";
    std::cout << "  " << progName << " --mode m2 -w nn_weights_047_m2.dat -i autoc-tracker.ini --source <srctraj.zst> -o xiao/src/generated/nn_program_m2.cpp\n";
}

// 038 P0-D FR-P0H (B): pathgen NN inputs now include arena-awareness
// (dist_to_boundary + inward_body), so gather_pathgen_inputs needs a
// FlightArena. On the desktop the backend holds one from the ini; the xiao
// firmware has no ConfigManager, so nn2cpp bakes a compile-time literal from
// these values (default = FlightArena struct defaults, override with -a).
//
// 039 D5: the baked literal is the geometry TEMPLATE, not the placement.
// The generated code exposes it via generatedNNProgramArenaTemplate() and
// gathers against an EXTERN `nnActiveArena()` the consumer must define —
// the firmware re-centers per engage (resolveEngageArena), desktop harnesses
// construct one explicitly. No definition ⇒ link failure (Constitution VII:
// no silent fallback placement).
// ⛔ 041 P2-3 — DEFAULTS DERIVE FROM `FlightArena`, they are not restated.
// This struct used to carry its own literal 80 / 5 / 100 — a THIRD copy of the
// arena geometry, alongside `FlightArena`'s defaults and the .ini keys — and it
// was still at those numbers after the arena moved twice. A stale default here
// bakes the wrong containment template into flight firmware, and the aircraft
// would resolve its engage arena around a cylinder the policy was never trained
// in. Deriving costs nothing and cannot go stale.
struct BakedArena {
    double radius_m;
    double floor_agl_m;
    double ceiling_agl_m;
};

// 041 P5-3 / 045 Phase 0d — the tracking-tube + leaky-streak constants, baked
// for the same reason as the arena: the firmware computes SCORE_GRAD_* from the
// virtual target's geometry, and that closed form is only correct against the
// surface the objective was shaped with.
using BakedCone = autoc::eval::ConeConstants;

// Emit the cone/tube constants the firmware needs for SCORE_GRAD_*.
static void emitConeContract(std::stringstream& code, const BakedCone& c) {
    code << "// 041 P5-3 / 045 Phase 0d — tracking-tube + leaky-streak constants from codegen.\n";
    code << "// SCORE_GRAD_* is computed against THESE; they must match the run that\n";
    code << "// produced the weights above, or the gradient points somewhere training\n";
    code << "// never rewarded.\n";
    code << "const autoc::eval::ConeConstants& generatedNNProgramConeConstants() {\n";
    code << "    static const autoc::eval::ConeConstants c{"
         << std::fixed << std::setprecision(6)
         << c.distScaleBehind << ", " << c.distScaleAhead << ", "
         << c.coneAngleDeg << ", " << c.streakThreshold << ", "
         << c.streakRampSec << ", " << c.streakMultiplierMax << ", "
         << c.coreRadius << ", " << c.apexOffset << ", "
         << c.goalAlong << ", " << c.coreAngleDeg << ", "
         << c.streakDecayRatio << "};\n";
    code << "    return c;\n";
    code << "}\n\n";
}

// 041 P2-9 — emit the INPUT SCALE SIGNATURE beside the layout guard.
//
// WHY THE COUNT ASSERT IS NOT ENOUGH. `kGeneratedNNInputCount == NN_INPUT_COUNT`
// catches a LAYOUT change. P2-8 changed input SCALES with the layout untouched
// (still float[45]), so a genome baked before it has the right count and the
// WRONG UNITS: it compiles clean, passes the count assert, and flies wrong.
// That is the same silent-failure class the count assert exists to prevent, one
// level down — and `firmware_id` cannot catch it either, because it hashes the
// generated code TEXT while these constants live in nn_inputs.h, outside it.
//
// ⚠️ WHAT THIS DOES AND DOES NOT CATCH. It pins the scales of the tree that ran
// nn2cpp against the scales of the firmware tree that compiles the result. It
// does NOT pin the scales the genome was TRAINED with: the NN01 file carries
// weights and topology, not the config that shaped its inputs. In the normal
// workflow nn2cpp is built from the same tree as the trainer, so the check is
// meaningful — but a genome carried across a scale change and regenerated with
// a matching-era nn2cpp would still pass. Closing that needs the scales inside
// the genome file, which is a format change and is not this task.
// 044 FR-016 (c) — the genome's input-layout signature, baked and ASSERTED in
// the generated file. The count assert above cannot see a same-count reorder
// (slots renamed or moved); this one can, at firmware compile time, against the
// nn_inputs.h the firmware is actually built with.
static void emitLayoutSignature(std::stringstream& code, const NNGenome& genome) {
    char hex[32];
    std::snprintf(hex, sizeof(hex), "0x%016llxull", static_cast<unsigned long long>(genome.layout_signature));
    code << "// 044 FR-016 layout-signature guard — see tools/nn2cpp.cc.\n";
    code << "constexpr uint64_t kGeneratedLayoutSignature = " << hex << ";\n";
    code << "static_assert(kGeneratedLayoutSignature == kNNInputLayoutSignature,\n";
    code << "    \"Generated genome's input-layout signature != the compiled nn_inputs.h \"\n";
    code << "    \"(same count, different slot order / names / layout version). \"\n";
    code << "    \"REGENERATE with tools/nn2cpp from a genome trained on this layout.\");\n";
}

static void emitScaleSignature(std::stringstream& code) {
    struct S { const char* name; float value; };
    const S sig[] = {
        {"kCruiseSpeed_mps",       kCruiseSpeed_mps},
        {"kDistToBoundaryScale_m", kDistToBoundaryScale_m},
        {"kTargetDistScale_m",     kTargetDistScale_m},
        {"kClosingRateScale_mps",  kClosingRateScale_mps},
        {"kGyroScale_radps",              kGyroScale_radps},
        {"kAccelScale_g",                 kAccelScale_g},
        {"kAccelXScale_g",                kAccelXScale_g},
        {"kAccelYScale_g",                kAccelYScale_g},
        {"kBoundaryClosureRateScale_mps", kBoundaryClosureRateScale_mps},
        {"kTimeSinceSeenScale_s",         kTimeSinceSeenScale_s},
    };
    code << "\n// 041 P2-9 fail-loud INPUT SCALE guard. The input-count assert above catches\n";
    code << "// a LAYOUT change; P2-8 changed input SCALES with the layout untouched, so a\n";
    code << "// stale genome has the right count and the wrong units -- compiles clean,\n";
    code << "// passes that assert, flies wrong. These pin the units too.\n";
    for (const S& e : sig) {
        code << "static_assert(" << e.name << " == "
             << std::fixed << std::setprecision(9) << e.value << "f,\n";
        code << "    \"" << e.name
             << " changed since this file was generated: the genome's inputs were \"\n";
        code << "    \"scaled differently than this firmware will scale them. Same layout, \"\n";
        code << "    \"wrong physics -- invisible in sim, wrong in the air. REGENERATE.\");\n";
    }
}

// Emit the template accessor + the active-arena extern shared by both
// codegen paths (039 D5).
static void emitArenaContract(std::stringstream& code, const BakedArena& a) {
    code << "// 039 D5 — arena geometry TEMPLATE from codegen (-a R,F,C). Placement is\n";
    code << "// engage-scoped: the consumer owns the active arena (see nnActiveArena).\n";
    code << "const autoc::eval::FlightArena& generatedNNProgramArenaTemplate() {\n";
    code << "    static const autoc::eval::FlightArena t{"
         << std::fixed << std::setprecision(4)
         << a.radius_m << "f, " << a.floor_agl_m << "f, " << a.ceiling_agl_m << "f};\n";
    code << "    return t;\n";
    code << "}\n\n";
    code << "// Engage-scoped active arena — DEFINED BY THE CONSUMER (msplink.cpp on the\n";
    code << "// xiao, the test harness on desktop). Missing definition fails the link.\n";
    code << "extern const autoc::eval::FlightArena& nnActiveArena();\n\n";
}

// ============================================================
// 039 — compact SHA-256 (FIPS 180-4) for weight/firmware ids.
// Baked into the generated code so the flight log can tie a log
// file to the exact firmware + weight set (data-model.md §2.1).
// ============================================================
namespace sha256impl {
static const uint32_t K[64] = {
    0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
    0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
    0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
    0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
    0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
    0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
    0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
    0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
static inline uint32_t rotr(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }
}  // namespace sha256impl

// SHA-256 of `data`; writes 32-byte digest to `out`.
static void sha256(const uint8_t* data, size_t len, uint8_t out[32]) {
    using namespace sha256impl;
    uint32_t h[8] = {0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,
                     0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
    // Padded message: len + 1 + zeros + 8-byte big-endian bit length
    size_t padded = ((len + 8) / 64 + 1) * 64;
    std::vector<uint8_t> msg(padded, 0);
    if (len > 0) std::copy(data, data + len, msg.begin());
    msg[len] = 0x80;
    uint64_t bits = static_cast<uint64_t>(len) * 8;
    for (int i = 0; i < 8; i++) msg[padded - 1 - i] = static_cast<uint8_t>(bits >> (8 * i));

    for (size_t off = 0; off < padded; off += 64) {
        uint32_t w[64];
        for (int i = 0; i < 16; i++) {
            w[i] = (static_cast<uint32_t>(msg[off + 4*i]) << 24) |
                   (static_cast<uint32_t>(msg[off + 4*i + 1]) << 16) |
                   (static_cast<uint32_t>(msg[off + 4*i + 2]) << 8) |
                   static_cast<uint32_t>(msg[off + 4*i + 3]);
        }
        for (int i = 16; i < 64; i++) {
            uint32_t s0 = rotr(w[i-15], 7) ^ rotr(w[i-15], 18) ^ (w[i-15] >> 3);
            uint32_t s1 = rotr(w[i-2], 17) ^ rotr(w[i-2], 19) ^ (w[i-2] >> 10);
            w[i] = w[i-16] + s0 + w[i-7] + s1;
        }
        uint32_t a=h[0],b=h[1],c=h[2],d=h[3],e=h[4],f=h[5],g=h[6],hh=h[7];
        for (int i = 0; i < 64; i++) {
            uint32_t S1 = rotr(e,6) ^ rotr(e,11) ^ rotr(e,25);
            uint32_t ch = (e & f) ^ (~e & g);
            uint32_t t1 = hh + S1 + ch + K[i] + w[i];
            uint32_t S0 = rotr(a,2) ^ rotr(a,13) ^ rotr(a,22);
            uint32_t mj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t t2 = S0 + mj;
            hh=g; g=f; f=e; e=d+t1; d=c; c=b; b=a; a=t1+t2;
        }
        h[0]+=a; h[1]+=b; h[2]+=c; h[3]+=d; h[4]+=e; h[5]+=f; h[6]+=g; h[7]+=hh;
    }
    for (int i = 0; i < 8; i++) {
        out[4*i]   = static_cast<uint8_t>(h[i] >> 24);
        out[4*i+1] = static_cast<uint8_t>(h[i] >> 16);
        out[4*i+2] = static_cast<uint8_t>(h[i] >> 8);
        out[4*i+3] = static_cast<uint8_t>(h[i]);
    }
}

static std::string hex8(const uint8_t id[8]) {
    char buf[24];
    std::snprintf(buf, sizeof(buf), "%02x%02x%02x%02x%02x%02x%02x%02x",
                  id[0], id[1], id[2], id[3], id[4], id[5], id[6], id[7]);
    return std::string(buf);
}

// Emit the identity/metadata trailer appended to BOTH emissions (039):
//   - generatedNNWeightId[8]:   first 8 bytes of SHA-256 of the weight file
//   - generatedNNFirmwareId[8]: first 8 bytes of SHA-256 of the generated
//     code text ABOVE this trailer (the trailer can't hash itself)
//   - topology string + counts for the boot banner (039 US1)
static void emitIdentityTrailer(std::stringstream& code, const NNGenome& genome,
                                const std::vector<uint8_t>& weightFileBytes,
                                std::string* outWeightIdHex = nullptr,
                                std::string* outFirmwareIdHex = nullptr) {
    uint8_t wid[32];
    sha256(weightFileBytes.data(), weightFileBytes.size(), wid);
    const std::string bodySoFar = code.str();
    uint8_t fid[32];
    sha256(reinterpret_cast<const uint8_t*>(bodySoFar.data()), bodySoFar.size(), fid);
    if (outWeightIdHex) *outWeightIdHex = hex8(wid);
    if (outFirmwareIdHex) *outFirmwareIdHex = hex8(fid);

    std::ostringstream topo;
    for (size_t i = 0; i < genome.topology.size(); i++) {
        if (i > 0) topo << "->";
        topo << genome.topology[i];
        if (i < genome.recurrent.size() && genome.recurrent[i]) topo << "r";
    }

    code << "// 039 — identity trailer. firmware_id hashes the code text above this\n";
    code << "// line (regenerating with identical inputs+tool reproduces it modulo the\n";
    code << "// timestamp comment); weight_id hashes the input weight file bytes.\n";
    auto emitId = [&code](const char* name, const uint8_t* id) {
        code << "const uint8_t " << name << "[8] = {";
        for (int i = 0; i < 8; i++) {
            if (i > 0) code << ", ";
            char b[8];
            std::snprintf(b, sizeof(b), "0x%02x", id[i]);
            code << b;
        }
        code << "};\n";
    };
    emitId("generatedNNWeightId", wid);
    emitId("generatedNNFirmwareId", fid);
    code << "const char* generatedNNTopologyString = \"" << topo.str() << "\";\n";
    code << "const int generatedNNInputCount = " << genome.topology.front() << ";\n";
    code << "const int generatedNNWeightCount = " << genome.weights.size() << ";\n";
}

// Generate code that uses the portable nn_forward() function with static weight array
std::string generatePortableCode(const NNGenome& genome, const std::string& functionName,
                                  const std::string& sourceFile, const BakedArena& arena, const BakedCone& cone,
                                  const std::vector<uint8_t>& weightFileBytes) {
    std::stringstream code;

    auto now = std::chrono::system_clock::now();
    auto now_t = std::chrono::system_clock::to_time_t(now);
    char timebuf[64];
    std::strftime(timebuf, sizeof(timebuf), "%Y-%m-%dT%H:%M:%SZ", std::gmtime(&now_t));

    code << "// Auto-generated NN evaluator function\n";
    code << "// Generated: " << timebuf << "\n";
    code << "//\n";
    code << "// Source NN Information:\n";
    code << "//   Weight file: " << sourceFile << "\n";
    code << "//   Source:      " << genome.source << "\n";
    code << "//   Topology:    ";
    for (size_t i = 0; i < genome.topology.size(); i++) {
        if (i > 0) code << " -> ";
        code << genome.topology[i];
        if (i < genome.recurrent.size() && genome.recurrent[i]) code << "r";
    }
    code << "\n";
    code << "//   Weights:     " << genome.weights.size() << "\n";
    code << "//   Fitness:     " << std::fixed << std::setprecision(6) << genome.fitness << "\n";
    code << "//   Sigma:       " << std::fixed << std::setprecision(6) << genome.mutation_sigma << "\n";
    code << "//\n";
    code << "#include \"nn_program.h\"\n\n";

    // Topology
    code << "static const int nn_topology[] = {";
    for (size_t i = 0; i < genome.topology.size(); i++) {
        if (i > 0) code << ", ";
        code << genome.topology[i];
    }
    code << "};\n";
    code << "static const int nn_num_layers = " << genome.topology.size() << ";\n\n";

    // 041 P2-2 — FAIL-LOUD LAYOUT GUARD, emitted into the generated file.
    //
    // ⛔ This is why the generated file is safe to fly. `gather_pathgen_inputs`
    // writes `NN_INPUT_COUNT` floats into an `NNInputs`; the forward pass below
    // multiplies them against a weight array baked HERE, at codegen time. If the
    // two disagree — a firmware built against a stale generated file, which is
    // exactly the state this tree was in (37 baked vs 45 compiled) — the
    // forward pass reads past the end of `nn_weights` and flies on whatever is
    // next in flash. Nothing in the build said so, and nothing at runtime would:
    // the aircraft would simply fly badly, in the air, once.
    //
    // The assert lives in the GENERATED artifact rather than in nn2cpp because
    // the mismatch is between that artifact and whatever firmware tree it is
    // later compiled into — which nn2cpp cannot see.
    code << "// 041 P2-2 fail-loud layout guard — see tools/nn2cpp.cc for why.\n";
    code << "constexpr int kGeneratedNNInputCount = " << genome.topology.front() << ";\n";
    code << "static_assert(kGeneratedNNInputCount == NN_INPUT_COUNT,\n";
    code << "    \"Generated NN input count != the compiled NNInputs layout. This file \"\n";
    code << "    \"was generated against a different nn_inputs.h, so the forward pass \"\n";
    code << "    \"would read PAST THE END of nn_weights and fly on garbage. \"\n";
    code << "    \"REGENERATE with tools/nn2cpp -- never relax this.\");\n";
    emitScaleSignature(code);
    emitLayoutSignature(code, genome);
    // ⚠️ There is deliberately NO companion assert on the weight count against
    // NN_WEIGHT_COUNT. That would assert "this genome has the project's current
    // standard hidden widths", which is a different and weaker claim — it would
    // reject a legitimately narrower experimental genome while catching nothing
    // the input assert misses. The generated file's topology array and its
    // weight array are sized from each other by construction here, so the only
    // way they can disagree with the FIRMWARE is at the input boundary, which
    // is exactly what the assert above covers.
    code << "\n";


    // Recurrent flags (spec 027). Emitted even when all-false so xiao build
    // can switch on compile-time feedforward-only simpler path if wanted.
    const bool any_recurrent = std::any_of(genome.recurrent.begin(),
        genome.recurrent.end(), [](uint8_t v) { return v != 0; });
    code << "static const bool nn_recurrent[] = {";
    for (size_t i = 0; i < genome.topology.size(); i++) {
        if (i > 0) code << ", ";
        code << ((i < genome.recurrent.size() && genome.recurrent[i]) ? "true" : "false");
    }
    code << "};\n";

    int hidden_total = 0;
    for (size_t i = 0; i < genome.topology.size() && i < genome.recurrent.size(); i++) {
        if (genome.recurrent[i]) hidden_total += genome.topology[i];
    }
    code << "static float nn_hidden_state[" << (hidden_total > 0 ? hidden_total : 1) << "] = {0};\n";
    code << "static const int nn_hidden_state_size = " << hidden_total << ";\n\n";

    // Weights — formatted 8 per line for readability
    code << "static const float nn_weights[" << genome.weights.size() << "] = {\n";
    for (size_t i = 0; i < genome.weights.size(); i++) {
        if (i % 8 == 0) code << "    ";
        code << std::scientific << std::setprecision(8) << genome.weights[i] << "f";
        if (i < genome.weights.size() - 1) code << ",";
        if (i % 8 == 7 || i == genome.weights.size() - 1) code << "\n";
        else code << " ";
    }
    code << "};\n\n";

    // Topology vectors (needed by nn_forward / nn_forward_recurrent)
    code << "static const std::vector<int>& getTopology() {\n";
    code << "    static const std::vector<int> t(nn_topology, nn_topology + nn_num_layers);\n";
    code << "    return t;\n";
    code << "}\n";
    code << "static const std::vector<uint8_t>& getRecurrent() {\n";
    code << "    static const std::vector<uint8_t> r = [] {\n";
    code << "        std::vector<uint8_t> v(nn_num_layers);\n";
    code << "        for (int i = 0; i < nn_num_layers; i++) v[i] = nn_recurrent[i] ? 1 : 0;\n";
    code << "        return v;\n";
    code << "    }();\n";
    code << "    return r;\n";
    code << "}\n\n";

    // Reset function (spec 027 Q4): zero hidden state. Call on span start.
    code << "void generatedNNProgramReset() {\n";
    code << "    for (int i = 0; i < nn_hidden_state_size; i++) nn_hidden_state[i] = 0.0f;\n";
    code << "}\n\n";

    emitArenaContract(code, arena);
    emitConeContract(code, cone);

    // Main function
    code << "gp_scalar " << functionName << "(PathProvider& pathProvider, AircraftState& aircraftState, gp_scalar arg) {\n";
    code << "    NNInputs inputs = {};\n";
    code << "    gather_pathgen_inputs(pathProvider, aircraftState, nnActiveArena(), inputs);\n\n";
    code << "    float outputs[" << genome.topology.back() << "];\n";
    if (any_recurrent) {
        code << "    nn_forward_recurrent(nn_weights, getTopology(), getRecurrent(),\n";
        code << "                         reinterpret_cast<const float*>(&inputs), outputs, nn_hidden_state);\n\n";
    } else {
        code << "    nn_forward(nn_weights, getTopology(), reinterpret_cast<const float*>(&inputs), outputs);\n\n";
    }
    code << "    // Set control commands: pitch, roll, throttle (already [-1,1] via tanh)\n";
    code << "    aircraftState.setPitchCommand(static_cast<gp_scalar>(outputs[0]));\n";
    code << "    aircraftState.setRollCommand(static_cast<gp_scalar>(outputs[1]));\n";
    code << "    aircraftState.setThrottleCommand(static_cast<gp_scalar>(outputs[2]));\n\n";
    code << "    // Capture I/O for telemetry logging\n";
    code << "    aircraftState.setNNData(inputs, outputs, " << genome.topology.back() << ");\n\n";
    code << "    return static_cast<gp_scalar>(outputs[0]); // return pitch for compatibility\n";
    code << "}\n\n";

    // Source identifier
    code << "const char* generatedNNProgramSource = \"" << genome.source << "\";\n";

    emitIdentityTrailer(code, genome, weightFileBytes);

    return code.str();
}

// Generate code with unrolled layer loops — no std::vector, no nn_forward /
// nn_forward_recurrent call. 039 D6: recurrent layers unroll with persistent
// static hidden-state registers (h read during the layer MACs, committed
// after the full layer — double-buffered via the out buffer, so no
// read-after-write). Accumulation order matches nn_forward_recurrent
// exactly: sum = (B[j] + Σ W·x) + (Σ W_hh·h), tanh via fast_tanh — the
// desktop equivalence test asserts bit-identical outputs.
std::string generateUnrolledCode(const NNGenome& genome, const std::string& functionName,
                                  const std::string& sourceFile, const BakedArena& arena, const BakedCone& cone,
                                  const std::vector<uint8_t>& weightFileBytes) {
    std::stringstream code;

    auto now = std::chrono::system_clock::now();
    auto now_t = std::chrono::system_clock::to_time_t(now);
    char timebuf[64];
    std::strftime(timebuf, sizeof(timebuf), "%Y-%m-%dT%H:%M:%SZ", std::gmtime(&now_t));

    code << "// Auto-generated NN evaluator function (unrolled)\n";
    code << "// Generated: " << timebuf << "\n";
    code << "//\n";
    code << "// Source NN Information:\n";
    code << "//   Weight file: " << sourceFile << "\n";
    code << "//   Source:      " << genome.source << "\n";
    code << "//   Topology:    ";
    for (size_t i = 0; i < genome.topology.size(); i++) {
        if (i > 0) code << " -> ";
        code << genome.topology[i];
        if (i < genome.recurrent.size() && genome.recurrent[i]) code << "r";
    }
    code << "\n";
    code << "//   Weights:     " << genome.weights.size() << "\n";
    code << "//   Fitness:     " << std::fixed << std::setprecision(6) << genome.fitness << "\n";
    code << "//   Sigma:       " << std::fixed << std::setprecision(6) << genome.mutation_sigma << "\n";
    code << "//\n";
    code << "#include \"nn_program.h\"\n\n";

    // Weights
    code << "static const float nn_weights[" << genome.weights.size() << "] = {\n";
    for (size_t i = 0; i < genome.weights.size(); i++) {
        if (i % 8 == 0) code << "    ";
        code << std::scientific << std::setprecision(8) << genome.weights[i] << "f";
        if (i < genome.weights.size() - 1) code << ",";
        if (i % 8 == 7 || i == genome.weights.size() - 1) code << "\n";
        else code << " ";
    }
    code << "};\n\n";

    // 041 P2-2 — FAIL-LOUD LAYOUT GUARD (see the same block in
    // generateNNProgramCode above, and tools/nn2cpp.cc's rationale there).
    // ⛔ THIS is the path the xiao actually uses: the unrolled generator. The
    // tree shipped 37 baked inputs against 45 compiled with nothing objecting,
    // which would have had the flight forward pass read past the end of
    // nn_weights. A compile error naming both numbers costs nothing.
    code << "// 041 P2-2 fail-loud layout guard — see tools/nn2cpp.cc for why.\n";
    code << "constexpr int kGeneratedNNInputCount = " << genome.topology.front() << ";\n";
    code << "static_assert(kGeneratedNNInputCount == NN_INPUT_COUNT,\n";
    code << "    \"Generated NN input count != the compiled NNInputs layout. This file \"\n";
    code << "    \"was generated against a different nn_inputs.h, so the unrolled \"\n";
    code << "    \"forward pass would read PAST THE END of nn_weights and fly on \"\n";
    code << "    \"garbage. REGENERATE with tools/nn2cpp -- never relax this.\");\n";
    emitScaleSignature(code);
    emitLayoutSignature(code, genome);
    // (No companion weight-count assert — see the rationale at the same guard in
    // generateNNProgramCode above.)
    code << "\n";

    // 039 D6 — persistent recurrent state registers, one static array per
    // recurrent layer, surviving between calls. W_hh blocks live at the tail
    // of nn_weights (NNGenome layout), in layer-index order.
    int ff_total = 0;
    for (size_t i = 0; i + 1 < genome.topology.size(); i++) {
        ff_total += genome.topology[i] * genome.topology[i + 1] + genome.topology[i + 1];
    }
    bool any_recurrent = false;
    for (size_t l = 0; l < genome.topology.size() && l < genome.recurrent.size(); l++) {
        if (genome.recurrent[l]) {
            any_recurrent = true;
            code << "// h state for recurrent layer " << l << " (size "
                 << genome.topology[l] << ")\n";
            code << "static float nn_h_l" << l << "[" << genome.topology[l] << "] = {0};\n";
        }
    }
    if (any_recurrent) code << "\n";

    // Reset hook: zero all recurrent state. Call at engage/span start
    // (nn_reset semantics — same contract as the table-driven emission).
    code << "void generatedNNProgramReset() {\n";
    for (size_t l = 0; l < genome.topology.size() && l < genome.recurrent.size(); l++) {
        if (genome.recurrent[l]) {
            code << "    for (int i = 0; i < " << genome.topology[l]
                 << "; i++) nn_h_l" << l << "[i] = 0.0f;\n";
        }
    }
    code << "}\n\n";

    emitArenaContract(code, arena);
    emitConeContract(code, cone);

    // Main function with unrolled loops
    int max_layer = *std::max_element(genome.topology.begin(), genome.topology.end());
    code << "gp_scalar " << functionName << "(PathProvider& pathProvider, AircraftState& aircraftState, gp_scalar arg) {\n";
    code << "    NNInputs inputs = {};\n";
    code << "    gather_pathgen_inputs(pathProvider, aircraftState, nnActiveArena(), inputs);\n";
    code << "    const float* input_floats = reinterpret_cast<const float*>(&inputs);\n\n";

    // Layer buffers — fixed-size on stack
    code << "    float buf_a[" << max_layer << "], buf_b[" << max_layer << "];\n\n";

    // Copy inputs to buf_a
    code << "    // Copy inputs\n";
    code << "    for (int i = 0; i < " << genome.topology.front() << "; i++) buf_a[i] = input_floats[i];\n\n";

    // Unrolled layer computation. Recurrent layers (039 D6): the out buffer
    // doubles as the h_new staging area — h is READ throughout the j loop and
    // committed only after the full layer, exactly nn_forward_recurrent's
    // ordering (no read-after-write on h within a tick).
    int weight_offset = 0;
    int whh_offset = 0;  // running offset into the W_hh tail (layer-index order)
    bool a_is_input = true;
    for (size_t layer = 0; layer + 1 < genome.topology.size(); layer++) {
        int in_size = genome.topology[layer];
        int out_size = genome.topology[layer + 1];
        const bool out_is_recurrent = (layer + 1 < genome.recurrent.size())
                                      && genome.recurrent[layer + 1];
        std::string in_buf = a_is_input ? "buf_a" : "buf_b";
        std::string out_buf = a_is_input ? "buf_b" : "buf_a";
        std::string h_arr = "nn_h_l" + std::to_string(layer + 1);

        code << "    // Layer " << layer << ": " << in_size << " -> " << out_size
             << (out_is_recurrent ? " (recurrent)" : "") << "\n";
        code << "    {\n";
        code << "        const float* W = nn_weights + " << weight_offset << ";\n";
        code << "        const float* B = nn_weights + " << (weight_offset + in_size * out_size) << ";\n";
        if (out_is_recurrent) {
            code << "        const float* Whh = nn_weights + " << (ff_total + whh_offset) << ";\n";
        }
        code << "        for (int j = 0; j < " << out_size << "; j++) {\n";
        code << "            float sum = B[j];\n";
        code << "            for (int i = 0; i < " << in_size << "; i++) {\n";
        code << "                sum += W[j * " << in_size << " + i] * " << in_buf << "[i];\n";
        code << "            }\n";
        if (out_is_recurrent) {
            code << "            float hh = 0.0f;\n";
            code << "            for (int i = 0; i < " << out_size << "; i++) {\n";
            code << "                hh += Whh[j * " << out_size << " + i] * " << h_arr << "[i];\n";
            code << "            }\n";
            code << "            sum = sum + hh;\n";
        }
        code << "            " << out_buf << "[j] = static_cast<float>(fast_tanh(static_cast<gp_scalar>(sum)));\n";
        code << "        }\n";
        if (out_is_recurrent) {
            code << "        // Commit h_t (after the full layer — double-buffered)\n";
            code << "        for (int j = 0; j < " << out_size << "; j++) "
                 << h_arr << "[j] = " << out_buf << "[j];\n";
        }
        code << "    }\n\n";

        weight_offset += in_size * out_size + out_size;
        if (out_is_recurrent) whh_offset += out_size * out_size;
        a_is_input = !a_is_input;
    }

    // After the loop, a_is_input tracks which buffer has the final result.
    // a_is_input flips each layer: for odd layer count result is in buf_b, even in buf_a.
    std::string result_buf = a_is_input ? "buf_a" : "buf_b";

    code << "    // Set control commands from " << result_buf << "\n";
    code << "    aircraftState.setPitchCommand(static_cast<gp_scalar>(" << result_buf << "[0]));\n";
    code << "    aircraftState.setRollCommand(static_cast<gp_scalar>(" << result_buf << "[1]));\n";
    code << "    aircraftState.setThrottleCommand(static_cast<gp_scalar>(" << result_buf << "[2]));\n\n";
    code << "    // Capture I/O for telemetry logging\n";
    code << "    aircraftState.setNNData(inputs, " << result_buf << ", 3);\n\n";
    code << "    return static_cast<gp_scalar>(" << result_buf << "[0]); // return pitch for compatibility\n";
    code << "}\n\n";

    // Source identifier
    code << "const char* generatedNNProgramSource = \"" << genome.source << "\";\n";

    emitIdentityTrailer(code, genome, weightFileBytes);

    return code.str();
}

// 047 FR-018 — unrolled M2 virtual-target tracker firmware export.
// Emits:
//   - unrolled 70->32->16r->3 NN (generatedNNProgramM2 + generatedNNProgramReset)
//   - baked TickRuleConfig (camera/beacons/airframe/signal/acquisition/PERFECT) & CrashHullRadius
//   - 6 Flash-resident PackedTargetSample arrays + generatedM2VirtualTargets[6]
//   - generatedM2SourceLibraryId[8] + generatedM2SourceRunKey
//   - Layout v7 kTrackerInputLayoutSignature + TRACKER_NN_INPUT_COUNT + scale static_asserts
struct M2ExportResult {
    std::string code;
    std::string weightIdHex;
    std::string firmwareIdHex;
    std::string sourceLibIdHex;
};

static bool generateUnrolledM2Code(
    const NNGenome& genome,
    const std::string& functionName,
    const std::string& weightFile,
    const std::string& iniFile,
    const AutocConfig& cfg,
    const BakedArena& arena,
    const BakedCone& cone,
    const std::vector<uint8_t>& weightFileBytes,
    const std::array<const SourceScenarioTrajectory*, autoc::eval::kEmbeddedVirtualTargetCount>& selected,
    const uint8_t sourceLibId[8],
    const std::string& sourceRunKey,
    M2ExportResult& out,
    std::string& errorOut) {

    using namespace autoc::eval;

    // Pack all 6 trajectories up front so any >250 m coordinate fails loud before emitting.
    std::array<std::vector<PackedTargetSample>, kEmbeddedVirtualTargetCount> packedSlots;
    for (int slot = 0; slot < kEmbeddedVirtualTargetCount; ++slot) {
        const SourceScenarioTrajectory* tr = selected[slot];
        packedSlots[slot].reserve(tr->samples.size());
        for (size_t k = 0; k < tr->samples.size(); ++k) {
            PackedTargetSample ps{};
            if (!packTargetSample(tr->samples[k].position, tr->samples[k].orientation, ps)) {
                std::ostringstream oss;
                oss << "slot " << slot << " (scenario " << tr->sourceScenarioIndex
                    << ") sample " << k << " exceeds ±" << kPackedTargetPosMaxM
                    << " m range: pos=(" << tr->samples[k].position.x() << ", "
                    << tr->samples[k].position.y() << ", " << tr->samples[k].position.z() << ")";
                errorOut = oss.str();
                return false;
            }
            packedSlots[slot].push_back(ps);
        }
    }

    std::stringstream code;
    auto now = std::chrono::system_clock::now();
    auto now_t = std::chrono::system_clock::to_time_t(now);
    char timebuf[64];
    std::strftime(timebuf, sizeof(timebuf), "%Y-%m-%dT%H:%M:%SZ", std::gmtime(&now_t));

    code << "// Auto-generated M2 virtual-target NN evaluator (unrolled)\n";
    code << "// Generated: " << timebuf << "\n";
    code << "//\n";
    code << "// Source M2 NN Information:\n";
    code << "//   Weight file: " << weightFile << "\n";
    code << "//   Ini file:    " << iniFile << "\n";
    code << "//   Source:      " << genome.source << "\n";
    code << "//   Source Lib:  " << sourceRunKey << " (id=" << hex8(sourceLibId) << ")\n";
    code << "//   Topology:    ";
    for (size_t i = 0; i < genome.topology.size(); i++) {
        if (i > 0) code << " -> ";
        code << genome.topology[i];
        if (i < genome.recurrent.size() && genome.recurrent[i]) code << "r";
    }
    code << "\n";
    code << "//   Weights:     " << genome.weights.size() << "\n";
    code << "//   Fitness:     " << std::fixed << std::setprecision(6) << genome.fitness << "\n";
    code << "//\n";
    code << "#include \"nn_program.h\"\n\n";

    // Weights
    code << "static const float nn_weights[" << genome.weights.size() << "] = {\n";
    for (size_t i = 0; i < genome.weights.size(); i++) {
        if (i % 8 == 0) code << "    ";
        code << std::scientific << std::setprecision(8) << genome.weights[i] << "f";
        if (i < genome.weights.size() - 1) code << ",";
        if (i % 8 == 7 || i == genome.weights.size() - 1) code << "\n";
        else code << " ";
    }
    code << "};\n\n";

    // Fail-loud M2 layout & scale guards
    code << "// 047 FR-018 fail-loud M2 layout guard.\n";
    code << "constexpr int kGeneratedNNInputCount = " << genome.topology.front() << ";\n";
    code << "static_assert(kGeneratedNNInputCount == TRACKER_NN_INPUT_COUNT,\n";
    code << "    \"Generated M2 NN input count != compiled TrackerInputs layout. REGENERATE.\");\n";
    emitScaleSignature(code);
    {
        char hex[32];
        std::snprintf(hex, sizeof(hex), "0x%016llxull", static_cast<unsigned long long>(genome.layout_signature));
        code << "constexpr uint64_t kGeneratedLayoutSignature = " << hex << ";\n";
        code << "static_assert(kGeneratedLayoutSignature == kTrackerInputLayoutSignature,\n";
        code << "    \"Generated M2 genome layout signature != compiled kTrackerInputLayoutSignature. REGENERATE.\");\n\n";
    }

    // Persistent recurrent state registers
    int ff_total = 0;
    for (size_t i = 0; i + 1 < genome.topology.size(); i++) {
        ff_total += genome.topology[i] * genome.topology[i + 1] + genome.topology[i + 1];
    }
    bool any_recurrent = false;
    for (size_t l = 0; l < genome.topology.size() && l < genome.recurrent.size(); l++) {
        if (genome.recurrent[l]) {
            any_recurrent = true;
            code << "static float nn_h_l" << l << "[" << genome.topology[l] << "] = {0};\n";
        }
    }
    if (any_recurrent) code << "\n";

    code << "void generatedNNProgramReset() {\n";
    for (size_t l = 0; l < genome.topology.size() && l < genome.recurrent.size(); l++) {
        if (genome.recurrent[l]) {
            code << "    for (int i = 0; i < " << genome.topology[l]
                 << "; i++) nn_h_l" << l << "[i] = 0.0f;\n";
        }
    }
    code << "}\n\n";

    emitArenaContract(code, arena);
    emitConeContract(code, cone);

    // Baked M2 TickRuleConfig + CrashHullRadius from autoc-tracker.ini (Constitution VII)
    code << "// 047 FR-018 / Constitution VII — baked M2 perception & hull config from " << iniFile << ".\n";
    code << "const autoc::eval::TickRuleConfig& generatedNNProgramTickRuleConfig() {\n";
    code << "    static const autoc::eval::TickRuleConfig cfg = []() {\n";
    code << "        autoc::eval::TickRuleConfig c{};\n";
    code << std::fixed << std::setprecision(8);
    code << "        c.camera.pixels_h = " << cfg.cameraPixelsH << ";\n";
    code << "        c.camera.pixels_v = " << cfg.cameraPixelsV << ";\n";
    code << "        c.camera.deg_per_px = static_cast<gp_scalar>(" << cfg.cameraDegPerPixel << "f);\n";
    code << "        c.camera.max_half_angle_deg = static_cast<gp_scalar>(" << cfg.cameraMaxHalfAngleDeg << "f);\n";
    code << "        c.camera.mount_offset_body = gp_vec3("
         << "static_cast<gp_scalar>(" << cfg.cameraMountOffsetX << "f), "
         << "static_cast<gp_scalar>(" << cfg.cameraMountOffsetY << "f), "
         << "static_cast<gp_scalar>(" << cfg.cameraMountOffsetZ << "f));\n";
    code << "        c.camera.mount_orientation_body = gp_quat::Identity();\n";
    code << "        c.beacon_left.wavelength_nm = " << static_cast<uint16_t>(cfg.beaconLeftWavelengthNm) << "u;\n";
    code << "        c.beacon_left.mount_body = gp_vec3("
         << "static_cast<gp_scalar>(" << cfg.beaconLeftMountX << "f), "
         << "static_cast<gp_scalar>(" << cfg.beaconLeftMountY << "f), "
         << "static_cast<gp_scalar>(" << cfg.beaconLeftMountZ << "f));\n";
    code << "        c.beacon_left.emission_axis_body = gp_vec3(static_cast<gp_scalar>(0.0f), static_cast<gp_scalar>(-1.0f), static_cast<gp_scalar>(0.0f));\n";
    code << "        c.beacon_right.wavelength_nm = " << static_cast<uint16_t>(cfg.beaconRightWavelengthNm) << "u;\n";
    code << "        c.beacon_right.mount_body = gp_vec3("
         << "static_cast<gp_scalar>(" << cfg.beaconRightMountX << "f), "
         << "static_cast<gp_scalar>(" << cfg.beaconRightMountY << "f), "
         << "static_cast<gp_scalar>(" << cfg.beaconRightMountZ << "f));\n";
    code << "        c.beacon_right.emission_axis_body = gp_vec3(static_cast<gp_scalar>(0.0f), static_cast<gp_scalar>(1.0f), static_cast<gp_scalar>(0.0f));\n";
    code << "        c.airframe.enabled = " << (cfg.airframeObstructionEnabled != 0 ? "true" : "false") << ";\n";
    code << "        c.airframe.wing_min = gp_vec3("
         << "static_cast<gp_scalar>(" << cfg.airframeWingMinX << "f), "
         << "static_cast<gp_scalar>(" << cfg.airframeWingMinY << "f), "
         << "static_cast<gp_scalar>(" << cfg.airframeWingMinZ << "f));\n";
    code << "        c.airframe.wing_max = gp_vec3("
         << "static_cast<gp_scalar>(" << cfg.airframeWingMaxX << "f), "
         << "static_cast<gp_scalar>(" << cfg.airframeWingMaxY << "f), "
         << "static_cast<gp_scalar>(" << cfg.airframeWingMaxZ << "f));\n";
    code << "        c.airframe.nose_min = gp_vec3("
         << "static_cast<gp_scalar>(" << cfg.airframeNoseMinX << "f), "
         << "static_cast<gp_scalar>(" << cfg.airframeNoseMinY << "f), "
         << "static_cast<gp_scalar>(" << cfg.airframeNoseMinZ << "f));\n";
    code << "        c.airframe.nose_max = gp_vec3("
         << "static_cast<gp_scalar>(" << cfg.airframeNoseMaxX << "f), "
         << "static_cast<gp_scalar>(" << cfg.airframeNoseMaxY << "f), "
         << "static_cast<gp_scalar>(" << cfg.airframeNoseMaxZ << "f));\n";
    code << "        c.airframe.prop_plane_x = static_cast<gp_scalar>(" << cfg.airframePropPlaneX << "f);\n";
    code << "        c.airframe.prop_axis_y = static_cast<gp_scalar>(" << cfg.airframePropAxisY << "f);\n";
    code << "        c.airframe.prop_axis_z = static_cast<gp_scalar>(" << cfg.airframePropAxisZ << "f);\n";
    code << "        c.airframe.prop_radius = static_cast<gp_scalar>(" << cfg.airframePropRadius << "f);\n";
    code << "        c.airframe.prop_attenuation = static_cast<gp_scalar>(" << cfg.airframePropAttenuation << "f);\n";
    code << "        c.cep_gate_threshold = static_cast<gp_scalar>(" << cfg.cepGateThreshold << "f);\n";
    code << "        c.signal.flux_constant = static_cast<gp_scalar>(" << cfg.signalFluxConstant << "f);\n";
    code << "        c.signal.optics_gain = static_cast<gp_scalar>(" << cfg.signalOpticsGain << "f);\n";
    code << "        c.signal.emission_flat_deg = static_cast<gp_scalar>(" << cfg.beaconEmissionFlatDeg << "f);\n";
    code << "        c.signal.emission_half_power_deg = static_cast<gp_scalar>(" << cfg.beaconEmissionHalfPowerDeg << "f);\n";
    code << "        c.signal.ambient_floor = static_cast<gp_scalar>(" << std::scientific << cfg.signalAmbientFloor << "f);\n";
    code << "        c.signal.noise_floor = static_cast<gp_scalar>(" << cfg.signalNoiseFloor << "f);\n";
    code << "        c.signal.ambient_knee = static_cast<gp_scalar>(" << cfg.signalAmbientKnee << "f);\n" << std::fixed;
    code << "        c.signal.cdma_penalty_db = static_cast<gp_scalar>(" << cfg.signalCdmaPenaltyDb << "f);\n";
    code << "        c.signal.q_floor_db = static_cast<gp_scalar>(" << cfg.signalQFloorDb << "f);\n";
    code << "        c.signal.q_saturation_db = static_cast<gp_scalar>(" << cfg.signalQSaturationDb << "f);\n";
    code << "        c.signal.detection_range_m = static_cast<gp_scalar>(" << cfg.cameraDetectionRangeM << "f);\n";
    code << "        c.signal.separation_min_px = static_cast<gp_scalar>(" << cfg.separationMinResolvablePx << "f);\n";
    code << "        c.signal.shared_element_px = static_cast<gp_scalar>(" << cfg.sharedElementPx << "f);\n";
    code << "        c.acquisition.code_word_ms = static_cast<gp_scalar>(" << cfg.acquisitionCodeWordMs << "f);\n";
    code << "        c.acquisition.cold_acquire_ms = static_cast<gp_scalar>(" << cfg.acquisitionColdMs << "f);\n";
    code << "        c.acquisition.hold_max_ms = static_cast<gp_scalar>(" << cfg.acquisitionHoldMaxMs << "f);\n";
    code << "        c.acquisition.coast_window_ms = static_cast<gp_scalar>(" << cfg.acquisitionCoastWindowMs << "f);\n";
    code << "        c.acquisition.confident_cep = static_cast<gp_scalar>(" << cfg.qualityConfidentCep << "f);\n";
    code << "        c.acquisition.tentative_cep = static_cast<gp_scalar>(" << cfg.qualityTentativeCep << "f);\n";
    code << "        c.acquisition.identity_uncertain_cep = static_cast<gp_scalar>(" << cfg.qualityIdentityUncertainCep << "f);\n";
    code << "        c.control_interval_ms = static_cast<gp_scalar>(" << cfg.controlIntervalMsec << ".0f);\n";
    code << "        c.obstruction_mount_offset = c.camera.mount_offset_body;\n";
    code << "        c.signal_mode = autoc::eval::TrackerSignalMode::PERFECT;\n";
    code << "        c.signal_layers = autoc::eval::hb1DefaultSignalLayers();\n";
    code << "        return c;\n";
    code << "    }();\n";
    code << "    return cfg;\n";
    code << "}\n\n";
    code << "const autoc::eval::CameraConfig& generatedNNProgramCameraConfig() { return generatedNNProgramTickRuleConfig().camera; }\n";
    code << "const autoc::eval::BeaconConfig& generatedNNProgramBeaconLeft() { return generatedNNProgramTickRuleConfig().beacon_left; }\n";
    code << "const autoc::eval::BeaconConfig& generatedNNProgramBeaconRight() { return generatedNNProgramTickRuleConfig().beacon_right; }\n";
    code << "const autoc::eval::AirframeObstruction& generatedNNProgramAirframeObstruction() { return generatedNNProgramTickRuleConfig().airframe; }\n";
    code << "gp_scalar generatedNNProgramCrashHullRadiusM() { return static_cast<gp_scalar>("
         << std::fixed << std::setprecision(6) << cfg.crashHullRadius << "f); }\n\n";

    // 6 Flash-resident packed virtual targets
    code << "// 047 FR-018 — 6 embedded M1 virtual target trajectories (Flash-resident).\n";
    for (int slot = 0; slot < kEmbeddedVirtualTargetCount; ++slot) {
        const auto& pts = packedSlots[slot];
        code << "static const autoc::eval::PackedTargetSample kM2TargetSamples_" << slot
             << "[" << pts.size() << "] = {\n";
        for (size_t k = 0; k < pts.size(); ++k) {
            const auto& p = pts[k];
            if (k % 2 == 0) code << "    ";
            code << "{{" << p.pos_ned[0] << "," << p.pos_ned[1] << "," << p.pos_ned[2] << "},{"
                 << p.quat_wxyz[0] << "," << p.quat_wxyz[1] << "," << p.quat_wxyz[2] << "," << p.quat_wxyz[3] << "}}";
            if (k + 1 < pts.size()) code << ",";
            if (k % 2 == 1 || k + 1 == pts.size()) code << "\n";
            else code << " ";
        }
        code << "};\n\n";
    }

    code << "const autoc::eval::EmbeddedVirtualTarget generatedM2VirtualTargets[" << kEmbeddedVirtualTargetCount << "] = {\n";
    for (int slot = 0; slot < kEmbeddedVirtualTargetCount; ++slot) {
        const SourceScenarioTrajectory* tr = selected[slot];
        const gp_scalar windMps = computeScenarioWindSpeedMps(
            tr->variation.scenarioSeed, cfg.windSpeedMinMps, cfg.windSpeedMaxMps);
        code << "    {" << tr->sourceScenarioIndex << ", "
             << static_cast<int>(tr->variation.pathVariantIndex) << ", "
             << static_cast<int>(tr->variation.windVariantIndex) << ", "
             << std::fixed << std::setprecision(4) << static_cast<float>(windMps) << "f, "
             << static_cast<uint16_t>(packedSlots[slot].size()) << "u, "
             << "kM2TargetSamples_" << slot << "}";
        if (slot + 1 < kEmbeddedVirtualTargetCount) code << ",";
        code << "\n";
    }
    code << "};\n\n";

    code << "const uint8_t generatedM2SourceLibraryId[8] = {";
    for (int i = 0; i < 8; ++i) {
        if (i > 0) code << ", ";
        char b[8];
        std::snprintf(b, sizeof(b), "0x%02x", sourceLibId[i]);
        code << b;
    }
    code << "};\n";
    code << "const char* generatedM2SourceRunKey = \"" << sourceRunKey << "\";\n\n";

    // Unrolled M2 forward pass
    const int max_layer = *std::max_element(genome.topology.begin(), genome.topology.end());
    code << "gp_scalar " << functionName << "(AircraftState& aircraftState, const TrackerInputs& inputs) {\n";
    code << "    const float* input_floats = reinterpret_cast<const float*>(&inputs);\n";
    code << "    float buf_a[" << max_layer << "], buf_b[" << max_layer << "];\n";
    code << "    for (int i = 0; i < " << genome.topology.front() << "; i++) buf_a[i] = input_floats[i];\n\n";

    int weight_offset = 0;
    int whh_offset = 0;
    bool a_is_input = true;
    for (size_t layer = 0; layer + 1 < genome.topology.size(); layer++) {
        int in_size = genome.topology[layer];
        int out_size = genome.topology[layer + 1];
        const bool out_is_recurrent = (layer + 1 < genome.recurrent.size())
                                      && genome.recurrent[layer + 1];
        std::string in_buf = a_is_input ? "buf_a" : "buf_b";
        std::string out_buf = a_is_input ? "buf_b" : "buf_a";
        std::string h_arr = "nn_h_l" + std::to_string(layer + 1);

        code << "    // Layer " << layer << ": " << in_size << " -> " << out_size
             << (out_is_recurrent ? " (recurrent)" : "") << "\n";
        code << "    {\n";
        code << "        const float* W = nn_weights + " << weight_offset << ";\n";
        code << "        const float* B = nn_weights + " << (weight_offset + in_size * out_size) << ";\n";
        if (out_is_recurrent) {
            code << "        const float* Whh = nn_weights + " << (ff_total + whh_offset) << ";\n";
        }
        code << "        for (int j = 0; j < " << out_size << "; j++) {\n";
        code << "            float sum = B[j];\n";
        code << "            for (int i = 0; i < " << in_size << "; i++) {\n";
        code << "                sum += W[j * " << in_size << " + i] * " << in_buf << "[i];\n";
        code << "            }\n";
        if (out_is_recurrent) {
            code << "            float hh = 0.0f;\n";
            code << "            for (int i = 0; i < " << out_size << "; i++) {\n";
            code << "                hh += Whh[j * " << out_size << " + i] * " << h_arr << "[i];\n";
            code << "            }\n";
            code << "            sum = sum + hh;\n";
        }
        code << "            " << out_buf << "[j] = static_cast<float>(fast_tanh(static_cast<gp_scalar>(sum)));\n";
        code << "        }\n";
        if (out_is_recurrent) {
            code << "        for (int j = 0; j < " << out_size << "; j++) "
                 << h_arr << "[j] = " << out_buf << "[j];\n";
        }
        code << "    }\n\n";

        weight_offset += in_size * out_size + out_size;
        if (out_is_recurrent) whh_offset += out_size * out_size;
        a_is_input = !a_is_input;
    }

    const std::string result_buf = a_is_input ? "buf_a" : "buf_b";
    code << "    aircraftState.setPitchCommand(static_cast<gp_scalar>(" << result_buf << "[0]));\n";
    code << "    aircraftState.setRollCommand(static_cast<gp_scalar>(" << result_buf << "[1]));\n";
    code << "    aircraftState.setThrottleCommand(static_cast<gp_scalar>(" << result_buf << "[2]));\n";
    code << "    aircraftState.setNNData(inputs, " << result_buf << ", 3);\n";
    code << "    return static_cast<gp_scalar>(" << result_buf << "[0]);\n";
    code << "}\n\n";

    code << "const char* generatedNNProgramSource = \"" << genome.source << "\";\n";
    emitIdentityTrailer(code, genome, weightFileBytes, &out.weightIdHex, &out.firmwareIdHex);
    out.sourceLibIdHex = hex8(sourceLibId);
    out.code = code.str();
    return true;
}

static bool parseScenariosList(const std::string& text, std::vector<int>& out, std::string& err) {
    out.clear();
    std::stringstream ss(text);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
        if (tok.empty()) {
            err = "empty token in --scenarios list: '" + text + "'";
            return false;
        }
        try {
            size_t pos = 0;
            int v = std::stoi(tok, &pos);
            if (pos != tok.size()) {
                err = "invalid integer '" + tok + "' in --scenarios";
                return false;
            }
            out.push_back(v);
        } catch (const std::exception&) {
            err = "invalid integer '" + tok + "' in --scenarios";
            return false;
        }
    }
    if (static_cast<int>(out.size()) != autoc::eval::kEmbeddedVirtualTargetCount) {
        err = "--scenarios requires exactly " + std::to_string(autoc::eval::kEmbeddedVirtualTargetCount)
              + " comma-separated indices, got " + std::to_string(out.size());
        return false;
    }
    return true;
}

int main(int argc, char** argv) {
    enum LongOpt { kOptMode = 1000, kOptSource, kOptScenarios };
    static struct option long_options[] = {
        {"mode", required_argument, 0, kOptMode},
        {"source", required_argument, 0, kOptSource},
        {"scenarios", required_argument, 0, kOptScenarios},
        {"input", required_argument, 0, 'w'},   // legacy spelling of --weights
        {"output", required_argument, 0, 'o'},
        {"function", required_argument, 0, 'f'},
        {"portable", no_argument, 0, 'p'},
        {"ini", required_argument, 0, 'i'},
        {"config", required_argument, 0, 'i'},   // convention alias
        {"weights", required_argument, 0, 'w'},
        {"help", no_argument, 0, 'h'},
        {0, 0, 0, 0}
    };

    std::string mode = "m1";
    std::string sourceArg;
    std::string scenariosArg;
    std::string inputFile;
    std::string outputFile = "nn_program_generated.cpp";
    std::string functionName;
    bool unrolled = true;  // 044: the xiao form is the default; -p for analytics
    BakedArena arena{};
    BakedCone cone{};
    std::string iniFile = "autoc.ini";  // the ONE source for both
    int option_index = 0;
    int c;

    while ((c = getopt_long(argc, argv, "i:w:o:f:ph", long_options, &option_index)) != -1) {
        switch (c) {
            case kOptMode: mode = optarg; break;
            case kOptSource: sourceArg = optarg; break;
            case kOptScenarios: scenariosArg = optarg; break;
            case 'i': iniFile = optarg; break;
            case 'w': inputFile = optarg; break;
            case 'o': outputFile = optarg; break;
            case 'f': functionName = optarg; break;
            case 'p': unrolled = false; break;
            case 'h': printUsage(argv[0]); return 0;
            case '?': printUsage(argv[0]); return 1;
            default: break;
        }
    }

    if (mode != "m1" && mode != "m2") {
        std::cerr << "Error: --mode must be 'm1' or 'm2', got '" << mode << "'" << std::endl;
        return 1;
    }
    if (functionName.empty()) {
        functionName = (mode == "m2") ? "generatedNNProgramM2" : "generatedNNProgram";
    }
    if (mode == "m1") {
        if (!sourceArg.empty() || !scenariosArg.empty()) {
            std::cerr << "Error: --source and --scenarios are only valid with --mode m2" << std::endl;
            return 1;
        }
    } else if (!unrolled) {
        std::cerr << "Error: -p / --portable is not supported with --mode m2 (use --mode m1 -p for portable inspection)" << std::endl;
        return 1;
    }

    // ⚠️ 041 P5-3 flag change guard.
    {
        std::ifstream probe(iniFile, std::ios::binary);
        char magic[4] = {0, 0, 0, 0};
        if (probe.good()) probe.read(magic, 4);
        if (std::string(magic, 4) == "NN01") {
            std::cerr << "Error: -i got '" << iniFile << "', which is an NN01 WEIGHT file.\n"
                      << "       -i is the config file since 041 (it was the weight file before);\n"
                      << "       pass the genome with -w instead:\n"
                      << "         nn2cpp -w " << iniFile << " -i autoc.ini -o <out.cpp>"
                      << std::endl;
            return 1;
        }
    }

    Aws::SDKOptions awsOptions;
    const bool needAws = (mode == "m2");
    if (needAws) {
        Aws::InitAPI(awsOptions);
    }
    struct AwsShutdownGuard {
        bool active;
        Aws::SDKOptions* opts;
        ~AwsShutdownGuard() { if (active) Aws::ShutdownAPI(*opts); }
    } awsGuard{needAws, &awsOptions};

    ConfigManager::initialize(iniFile, std::cerr);
    const AutocConfig& cfg = ConfigManager::getConfig();
    {
        arena.radius_m      = cfg.flightArenaRadius;
        arena.floor_agl_m   = cfg.flightArenaFloorAGL;
        arena.ceiling_agl_m = cfg.flightArenaCeilingAGL;
        cone.distScaleBehind     = cfg.fitDistScaleBehind;
        cone.distScaleAhead      = cfg.fitDistScaleAhead;
        cone.coneAngleDeg        = cfg.fitConeAngleDeg;
        cone.streakThreshold     = cfg.fitStreakThreshold;
        cone.streakRampSec       = cfg.fitStreakRampSec;
        cone.streakMultiplierMax = cfg.fitStreakMultiplierMax;
        cone.coreRadius          = cfg.fitCoreRadius;
        cone.apexOffset          = cfg.fitApexOffset;
        cone.goalAlong           = cfg.fitGoalAlong;
        cone.coreAngleDeg        = cfg.fitCoreAngleDeg;
        cone.streakDecayRatio    = cfg.fitStreakDecayRatio;
    }

    if (inputFile.empty()) {
        std::cerr << "Error: weight file required (-w)\n"
                  << "NOTE: -i is now the CONFIG file (it was the weight file before 041);\n"
                  << "      pass the genome with -w." << std::endl;
        printUsage(argv[0]);
        return 1;
    }

    // Read NN weight file
    std::ifstream file(inputFile, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
        std::cerr << "Error: Cannot open input file: " << inputFile << std::endl;
        return 1;
    }

    std::streamsize size = file.tellg();
    file.seekg(0, std::ios::beg);

    std::vector<uint8_t> data(size);
    if (!file.read(reinterpret_cast<char*>(data.data()), size)) {
        std::cerr << "Error reading input file" << std::endl;
        return 1;
    }
    file.close();

    // Verify NN01 format
    if (!nn_detect_format(data.data(), data.size())) {
        std::cerr << "Error: Input file is not in NN01 format" << std::endl;
        return 1;
    }

    // Deserialize
    NNGenome genome;
    if (!nn_deserialize(data.data(), data.size(), genome)) {
        std::cerr << "Error deserializing NN genome" << std::endl;
        return 1;
    }

    if (mode == "m2") {
        // Fail-loud M2 config & genome validation (contracts/nn2cpp-m2-export.md §1)
        if (cfg.mode != "tracker") {
            std::cerr << "Error: --mode m2 requires Mode = tracker in '" << iniFile
                      << "' (found Mode = '" << cfg.mode << "')" << std::endl;
            return 1;
        }
        autoc::eval::TrackerSignalMode sigMode = autoc::eval::TrackerSignalMode::REALISTIC;
        if (!autoc::eval::parseTrackerSignalMode(cfg.trackerSignalMode, sigMode) ||
            sigMode != autoc::eval::TrackerSignalMode::PERFECT) {
            std::cerr << "Error: --mode m2 requires TrackerSignalMode = PERFECT in '" << iniFile
                      << "' (found '" << cfg.trackerSignalMode << "')" << std::endl;
            return 1;
        }
        if (genome.topology.empty() ||
            genome.topology.front() != TRACKER_NN_INPUT_COUNT ||
            genome.topology.back() != TRACKER_NN_OUTPUT_COUNT) {
            std::cerr << "Error: --mode m2 requires genome topology " << TRACKER_NN_INPUT_COUNT
                      << "->...->" << TRACKER_NN_OUTPUT_COUNT << ", got "
                      << (genome.topology.empty() ? 0 : genome.topology.front()) << "->...->"
                      << (genome.topology.empty() ? 0 : genome.topology.back()) << std::endl;
            return 1;
        }
        const std::string layoutErr = nn_check_genome_layout(genome);
        if (!layoutErr.empty()) {
            std::cerr << "Error: " << layoutErr << std::endl;
            return 1;
        }
        if (genome.layout_signature != kTrackerInputLayoutSignature) {
            std::cerr << "Error: genome layout_signature does not match kTrackerInputLayoutSignature" << std::endl;
            return 1;
        }

        const std::string resolvedSource = !sourceArg.empty() ? sourceArg : cfg.trackerSourceRun;
        if (resolvedSource.empty()) {
            std::cerr << "Error: --mode m2 requires --source <path-or-s3-key> (or TrackerSourceRun in "
                      << iniFile << ")" << std::endl;
            return 1;
        }

        std::vector<int> explicitScenarios;
        if (!scenariosArg.empty()) {
            std::string parseErr;
            if (!parseScenariosList(scenariosArg, explicitScenarios, parseErr)) {
                std::cerr << "Error: " << parseErr << std::endl;
                return 1;
            }
        }

        std::vector<SourceScenarioTrajectory> trajectories;
        std::string rawSourceBytes;
        std::string sourceRunKey;
        try {
            trajectories = loadSourceDmpWithRawBytes(resolvedSource, rawSourceBytes, sourceRunKey);
        } catch (const std::exception& e) {
            std::cerr << "Error loading M2 --source '" << resolvedSource << "': " << e.what() << std::endl;
            return 1;
        }

        std::array<const SourceScenarioTrajectory*, autoc::eval::kEmbeddedVirtualTargetCount> selected{};
        std::string selErr;
        if (!autoc::eval::selectEmbeddedVirtualTargets(
                trajectories, explicitScenarios, selected, selErr,
                cfg.windSpeedMinMps, cfg.windSpeedMaxMps)) {
            std::cerr << "Error selecting 6 virtual targets: " << selErr << std::endl;
            return 1;
        }

        uint8_t srcDigest[32];
        sha256(reinterpret_cast<const uint8_t*>(rawSourceBytes.data()), rawSourceBytes.size(), srcDigest);

        M2ExportResult m2Res;
        std::string genErr;
        if (!generateUnrolledM2Code(genome, functionName, inputFile, iniFile, cfg, arena, cone,
                                    data, selected, srcDigest, sourceRunKey, m2Res, genErr)) {
            std::cerr << "Error generating M2 code: " << genErr << std::endl;
            return 1;
        }

        std::ofstream outFile(outputFile);
        if (!outFile.is_open()) {
            std::cerr << "Error: Cannot create output file: " << outputFile << std::endl;
            return 1;
        }
        outFile << m2Res.code;
        outFile.close();

        std::cout << "Generated unrolled M2 NN evaluator: " << outputFile << std::endl;
        std::cout << "  Topology:          ";
        for (size_t i = 0; i < genome.topology.size(); i++) {
            if (i > 0) std::cout << " -> ";
            std::cout << genome.topology[i];
            if (i < genome.recurrent.size() && genome.recurrent[i]) std::cout << "r";
        }
        std::cout << std::endl;
        std::cout << "  Weights:           " << genome.weights.size() << std::endl;
        std::cout << "  Function:          " << functionName << "()" << std::endl;
        std::cout << "  weight_id:         " << m2Res.weightIdHex << std::endl;
        std::cout << "  firmware_id:       " << m2Res.firmwareIdHex << std::endl;
        std::cout << "  source_library_id: " << m2Res.sourceLibIdHex << std::endl;
        std::cout << "  sourceRunKey:      " << sourceRunKey << std::endl;
        std::cout << "  Arena:             " << std::fixed << std::setprecision(1)
                  << arena.radius_m << "," << arena.floor_agl_m << "," << arena.ceiling_agl_m
                  << "  [from " << iniFile << "]" << std::endl;
        std::cout << "  Camera:            " << cfg.cameraPixelsH << "x" << cfg.cameraPixelsV
                  << " @ " << std::setprecision(3) << cfg.cameraDegPerPixel << " deg/px"
                  << " maxHalf=" << std::setprecision(1) << cfg.cameraMaxHalfAngleDeg << " deg"
                  << " range=" << cfg.cameraDetectionRangeM << " m"
                  << " crashHull=" << std::setprecision(2) << cfg.crashHullRadius << " m"
                  << "  [from " << iniFile << "]" << std::endl;
        std::cout << "  Embedded virtual targets (6 slots):" << std::endl;
        for (int slot = 0; slot < autoc::eval::kEmbeddedVirtualTargetCount; ++slot) {
            const SourceScenarioTrajectory* tr = selected[slot];
            const gp_scalar windMps = autoc::eval::computeScenarioWindSpeedMps(
                tr->variation.scenarioSeed, cfg.windSpeedMinMps, cfg.windSpeedMaxMps);
            std::cout << "    slot " << slot
                      << " -> source_scenario_index=" << tr->sourceScenarioIndex
                      << " wind_variant=" << tr->variation.windVariantIndex
                      << " wind_speed_mps=" << std::fixed << std::setprecision(2)
                      << static_cast<double>(windMps)
                      << " sample_count=" << tr->samples.size() << std::endl;
        }
        return 0;
    }

    // M1 pathgen mode
    {
        const std::string layoutErr = nn_check_genome_layout(genome);
        if (!layoutErr.empty()) {
            std::cerr << "Error: " << layoutErr << std::endl;
            return 1;
        }
        if (unrolled && genome.topology.front() != NN_INPUT_COUNT) {
            std::cerr << "Error: genome input width " << genome.topology.front()
                      << " is not the pathgen (M1) layout's " << NN_INPUT_COUNT
                      << " -- unrolled nn2cpp generates the xiao M1 controller"
                      << " (use --mode m2 for M2 virtual-target export or -p for portable inspection)" << std::endl;
            return 1;
        }
    }

    std::string code;
    if (unrolled) {
        code = generateUnrolledCode(genome, functionName, inputFile, arena, cone, data);
    } else {
        code = generatePortableCode(genome, functionName, inputFile, arena, cone, data);
    }

    // Write output
    std::ofstream outFile(outputFile);
    if (!outFile.is_open()) {
        std::cerr << "Error: Cannot create output file: " << outputFile << std::endl;
        return 1;
    }
    outFile << code;
    outFile.close();

    std::cout << "Generated " << (unrolled ? "unrolled" : "portable") << " NN evaluator: " << outputFile << std::endl;
    std::cout << "  Topology:   ";
    for (size_t i = 0; i < genome.topology.size(); i++) {
        if (i > 0) std::cout << " -> ";
        std::cout << genome.topology[i];
    }
    std::cout << std::endl;
    std::cout << "  Weights:    " << genome.weights.size() << std::endl;
    std::cout << "  Function:   " << functionName << "()" << std::endl;
    std::cout << "  Fitness:    " << std::fixed << std::setprecision(6) << genome.fitness << std::endl;
    std::cout << "  Arena:      " << std::setprecision(1) << arena.radius_m << ","
              << arena.floor_agl_m << "," << arena.ceiling_agl_m
              << "  [from " << iniFile << "]" << std::endl;
    std::cout << "  Cone:       " << std::setprecision(3)
              << cone.distScaleBehind << "," << cone.distScaleAhead << ","
              << cone.coneAngleDeg << "," << cone.streakThreshold << ","
              << cone.streakRampSec << "," << cone.streakMultiplierMax
              << " goal=" << cone.goalAlong
              << " core=" << cone.coreRadius << "," << cone.apexOffset << ","
              << cone.coreAngleDeg
              << " decay=" << cone.streakDecayRatio
              << "  [from " << iniFile << "]" << std::endl;

    return 0;
}
