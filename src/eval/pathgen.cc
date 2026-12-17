#include "autoc/eval/pathgen.h"
#include "autoc/util/rng.h"

// 043 T100 -- aeroStandard slot-3 option storage (see pathgen.h).
static AeroStandardPath3 gAeroPath3 = AeroStandardPath3::FortyFiveLoop;
static unsigned int gAeroSeedA = 12345u;
void setAeroStandardOptions(AeroStandardPath3 path3, unsigned int seedA) { gAeroPath3 = path3; gAeroSeedA = seedA; }
AeroStandardPath3 aeroStandardPath3() { return gAeroPath3; }
unsigned int aeroStandardSeedA() { return gAeroSeedA; }
#include <cmath>
#include <iostream>
#include <ctime>
#include <cstdlib>


// Function to generate a random point within a cylinder
gp_vec3 randomPointInCylinder(gp_scalar radius, gp_scalar height, gp_scalar base) {
  // Generate random values
  gp_scalar r = radius * std::cbrtf(static_cast<gp_scalar>(rng::randDouble()));
  gp_scalar theta = static_cast<gp_scalar>(rng::randDouble()) * static_cast<gp_scalar>(M_PI * 2.0);
  gp_scalar z = base - static_cast<gp_scalar>(rng::randDouble()) * height;

  // Convert to Cartesian coordinates
  gp_scalar x = r * std::cos(theta);
  gp_scalar y = r * std::sin(theta);
  return gp_vec3(x, y, z);
}

// cubicInterpolate() is defined inline in include/autoc/eval/pathgen_core.h
// (047 FR-010: single canonical implementation shared with Xiao).

// Function to generate a smooth random paths within a half-sphere
std::vector<std::vector<Path>> generateSmoothPaths(const std::string& method, int numPaths, gp_scalar radius, gp_scalar height, unsigned int baseSeed) {
  std::vector<std::vector<Path>> paths;

  GeneratorMethod* generatorMethod;

  if (method == "random") {
    generatorMethod = new GenerateRandom();
  }
  else if (method == "classic") {
    generatorMethod = new GenerateClassic();
  }
  else if (method == "computedPaths") {
    generatorMethod = new GenerateComputedPaths();
  }
  else if (method == "longSequential") {
    generatorMethod = new GenerateLongSequential();
  }
  else if (method == "aeroStandard") {
    generatorMethod = new GenerateAeroStandard();
  }
  else if (method == "line") {
    generatorMethod = new GenerateLine();
  }
  else if (method == "progressiveDistance") {
    generatorMethod = new GenerateProgressiveDistance();
  }
  else {
    std::cerr << "Unknown path generation method: " << method << std::endl;
    assert(false);
  }

  // For 'random' method: create a NEW seed per path using an mt19937 instance
  // For all other methods (aeroStandard, etc): use the SAME baseSeed for all paths
  bool useNewSeedPerPath = (method == "random");
  std::mt19937 seedGenerator(baseSeed);

  for (int i = 0; i < numPaths; ++i) {
    unsigned int pathSeed = useNewSeedPerPath ? seedGenerator() : baseSeed;

    // Generate path in canonical coordinate frame (0,0,0)
    // Paths always live at origin — sims normalize aircraft position to match
    std::vector<Path> canonicalPath = generatorMethod->method(i, radius, height, 0.0f, pathSeed);

    paths.push_back(canonicalPath);
  }

  delete generatorMethod;
  return paths;
}
