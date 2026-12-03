#ifdef NDEBUG
#undef NDEBUG
#endif
#include "vexcommands/commands.hpp"
#include <cassert>
using namespace vexcommands;
int main() {
 Subsystem drive; int ended=0,interrupted=0,ticks=0;
 auto make=[&] { return std::make_unique<Functional>([]{},[&](double){++ticks;},[&]{return ticks>=2;},[&](bool b){++ended;interrupted+=b;},std::set<Subsystem*>{&drive}); };
 Scheduler s; assert(s.schedule(make()));assert(!s.schedule(make()));s.tick(.01);assert(!s.idle());s.tick(.01);assert(s.idle() && ended==1);
 ticks=0;assert(s.schedule(make()));s.cancelAll();assert(interrupted==1);
 bool rejected=false;try {auto g=Parallel(make(),make());} catch(const std::invalid_argument&) {rejected=true;}assert(rejected);
 assert(s.schedule(Sequence(WaitUntil([]{return true;}),WaitUntil([]{return true;}))));s.tick(.01);s.tick(.01);assert(s.idle());
}
