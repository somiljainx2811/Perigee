#include "link/link.h"
#include <chrono>
namespace sc::link {
uint32_t LoopbackTransport::Micros() {
    using namespace std::chrono;
    return static_cast<uint32_t>(duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count());
}
}  // namespace sc::link
