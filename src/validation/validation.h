// validation.h - Stage 7: repeatable engineering validation. Every scenario builds its own
// Mission (simulated world + flight software + link), injects disturbances / faults / link
// failures on a schedule, and evaluates quantitative pass/fail criteria. The same code backs the
// headless `perigee_validate` tool and the Validation editor in the GUI.
#pragma once
#include <atomic>
#include <functional>
#include <string>
#include <vector>

#include "core/fsw.h"

namespace sc::validation {

struct Metric {
    std::string name;
    double value = 0;
    std::string unit;
    std::string criterion;   // human readable, e.g. "< 0.25"
    bool pass = true;
};
struct Result {
    std::string id, title;
    bool pass = false;
    double wall_s = 0, sim_s = 0;
    std::vector<Metric> metrics;
    std::string note;
};
struct Scenario {
    std::string id, title, description;
    std::function<Result(uint64_t seed)> run;
};

const std::vector<Scenario>& Catalog();
// `cancel` (optional) is polled between runs; a cancelled run reports the runs completed so far and fails.
Result RunMonteCarlo(int runs, uint64_t seed0, std::function<void(int, int)> progress = nullptr, const std::atomic<bool>* cancel = nullptr);
std::string ToJson(const std::vector<Result>& r, uint64_t seed);
std::string ToText(const std::vector<Result>& r);

}  // namespace sc::validation
