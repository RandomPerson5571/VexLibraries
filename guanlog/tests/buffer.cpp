#include "guanlog/telemetry.hpp"
#include <cassert>
#include <limits>
#include <string>
int main() {
    guanlog::Buffer<2, 2> b;
    assert(!b.publish("bad,name", 1, 0));
    assert(!b.publish("x", std::numeric_limits<double>::infinity(), 0));
    assert(!b.publish(std::string(48, 'x').c_str(), 1, 0));
    assert(b.publish("x", 1, 0xffffffff));
    assert(b.publish("y", 2, 0, false));
    assert(!b.publish("z", 3, 0));
    assert(b.publish("x", 3, 1));
    assert(b.dropped() == 1);
    guanlog::Sample s;
    assert(b.pop(s) && s.value == 2 && s.sequence == 1);
    assert(b.pop(s) && s.value == 3 && s.time_ms == 1);
    assert(!b.pop(s));
    std::array<guanlog::Sample, 2> snapshot;
    assert(b.snapshot(snapshot) == 1 && snapshot[0].value == 3);
    assert(b.snapshot(snapshot) == 0);
    char line[128];
    guanlog::encode(snapshot[0], line, sizeof line);
    assert(std::string(line) == "GT1,1,2,x,3\n");
}
