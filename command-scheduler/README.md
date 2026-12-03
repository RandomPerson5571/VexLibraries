# VexCommands 0.1

Portable C++17 successor to the archived qwerty scheduler. Original headers remain byte-for-byte under `include/CommandScheduler`, `Commands`, `Subsystems`, and `Triggers`; they are historical sources, excluded from the new build. This is an API migration, not a drop-in replacement.

```cpp
#include "vexcommands/commands.hpp"
using namespace vexcommands;
Scheduler scheduler;
auto routine = Sequence(drive.moveTo(24, 36),
    Parallel(intake.run(127), drive.turnTo(90)),
    WaitUntil([&] { return intake.hasObject(); }));
scheduler.schedule(std::move(routine));
// In a single PROS task: scheduler.tick(0.01); pros::delay(10);
```

`drive` and `intake` above are application adapters you implement. Return `Ptr` commands from their methods, declare subsystem requirements, and stop actuators in `end`, including cancellation. Commands must tick without blocking. A persistent intake command prevents a Parallel group from completing until it finishes.

Ownership transfers to the scheduler. Sequences lock the union of their requirements. Parallel groups reject overlapping requirements. Scheduling conflicts return false and destroy the rejected command without starting it. `cancelAll()` interrupts active commands and releases locks. Commands are single-use. Call cancellation before destroying subsystems. Lifecycle callbacks must not throw or call scheduler methods; queue changes in your application for the next tick. Scheduler calls belong to one task; this scaffold does not add RTOS synchronization, defaults, triggers, or targeted cancellation yet.

Build: `cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure`.
For PROS copy `include/vexcommands/`; no host source or PROS dependency is required. Hardware integration remains unverified.
