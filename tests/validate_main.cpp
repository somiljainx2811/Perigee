// perigee_validate - headless engineering validation. Exit code 0 only if every scenario passes.
//   perigee_validate [--seed N] [--mc RUNS] [--only id] [--json file]
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include "validation/validation.h"
int main(int argc, char** argv) {
    uint64_t seed = 1; int mc = 0; const char* only = nullptr; const char* json = nullptr;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--seed") && i + 1 < argc) seed = std::strtoull(argv[++i], nullptr, 10);
        else if (!std::strcmp(argv[i], "--mc") && i + 1 < argc) mc = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--only") && i + 1 < argc) only = argv[++i];
        else if (!std::strcmp(argv[i], "--json") && i + 1 < argc) json = argv[++i];
    }
    std::vector<sc::validation::Result> all;
    for (const auto& s : sc::validation::Catalog()) {
        if (only && s.id != only) continue;
        std::fprintf(stderr, "running %s ...\n", s.id.c_str());
        all.push_back(s.run(seed));
        std::fputs(sc::validation::ToText({all.back()}).c_str(), stdout);
        std::fflush(stdout);
    }
    if (mc > 0) {
        all.push_back(sc::validation::RunMonteCarlo(mc, seed, [](int i, int n) { std::fprintf(stderr, "  monte carlo %d/%d\r", i + 1, n); }));
        std::fputs(sc::validation::ToText({all.back()}).c_str(), stdout);
    }
    int failed = 0; for (auto& r : all) if (!r.pass) ++failed;
    std::printf("\n%zu scenarios, %d failed\n", all.size(), failed);
    if (json) std::ofstream(json) << sc::validation::ToJson(all, seed);
    return failed ? 1 : 0;
}
