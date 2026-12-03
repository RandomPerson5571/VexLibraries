#pragma once
#include <algorithm>
#include <functional>
#include <memory>
#include <set>
#include <stdexcept>
#include <vector>
namespace vexcommands {
struct Subsystem { virtual ~Subsystem() = default; };
class Command {
 public:
  std::set<Subsystem*> requirements;
  virtual ~Command() = default;
  virtual void initialize() {}
  virtual void tick(double dt) = 0;
  virtual bool finished() const = 0;
  virtual void end(bool interrupted) { (void)interrupted; }
};
using Ptr = std::unique_ptr<Command>;
class Functional : public Command {
 std::function<void()> start_; std::function<void(double)> tick_;
 std::function<bool()> done_; std::function<void(bool)> end_;
 public:
 Functional(std::function<void()> start, std::function<void(double)> tick,
            std::function<bool()> done, std::function<void(bool)> end,
            std::set<Subsystem*> resources = {})
 : start_(start),tick_(tick),done_(done),end_(end) { requirements=std::move(resources); }
 void initialize() override { start_(); }
 void tick(double dt) override { tick_(dt); }
 bool finished() const override { return done_(); }
 void end(bool interrupted) override { end_(interrupted); }
};
inline Ptr WaitUntil(std::function<bool()> predicate) {
 return std::make_unique<Functional>([]{},[](double){},predicate,[](bool){});
}
class Group : public Command {
 std::vector<Ptr> children_; std::vector<bool> active_; size_t index_=0; bool parallel_;
 public:
 Group(std::vector<Ptr> children, bool parallel):children_(std::move(children)),parallel_(parallel) {
  for(auto& c:children_) {
   if(!c) throw std::invalid_argument("null child");
   for(auto* r:c->requirements) {
    if(parallel_ && requirements.count(r)) throw std::invalid_argument("parallel resource conflict");
    requirements.insert(r);
   }
  }
 }
 void initialize() override {
  index_=0; active_.assign(children_.size(),false);
  if(parallel_) { for(size_t i=0;i<children_.size();++i) { active_[i]=true; children_[i]->initialize(); } }
  else if(!children_.empty()) { active_[0]=true; children_[0]->initialize(); }
 }
 void tick(double dt) override {
  for(size_t i=0;i<children_.size();++i) if(active_[i]) {
   children_[i]->tick(dt);
   if(children_[i]->finished()) {
    children_[i]->end(false); active_[i]=false;
    if(!parallel_) { ++index_; if(index_<children_.size()) {active_[index_]=true;children_[index_]->initialize();} break; }
   }
  }
 }
 bool finished() const override {
  return parallel_ ? std::none_of(active_.begin(),active_.end(),[](bool b){return b;}) : index_==children_.size();
 }
 void end(bool interrupted) override {
  if(interrupted) for(size_t i=0;i<children_.size();++i) if(active_[i]) {children_[i]->end(true);active_[i]=false;}
 }
};
template<class... T> Ptr Sequence(T... commands) {
 std::vector<Ptr> v; (v.push_back(std::move(commands)),...); return std::make_unique<Group>(std::move(v),false);
}
template<class... T> Ptr Parallel(T... commands) {
 std::vector<Ptr> v; (v.push_back(std::move(commands)),...); return std::make_unique<Group>(std::move(v),true);
}
class Scheduler {
 std::vector<Ptr> active_;
 public:
 // Single owner/task. Reject conflicts atomically; cancel explicitly to replace.
 bool schedule(Ptr command) {
  if(!command) return false;
  for(auto& c:active_) for(auto* r:command->requirements) if(c->requirements.count(r)) return false;
  command->initialize(); active_.push_back(std::move(command)); return true;
 }
 void tick(double dt) {
  if(dt<=0) throw std::invalid_argument("dt must be positive");
  for(auto it=active_.begin();it!=active_.end();) {
   (*it)->tick(dt);
   if((*it)->finished()) {(*it)->end(false);it=active_.erase(it);} else ++it;
  }
 }
 void cancelAll() {for(auto& c:active_) c->end(true);active_.clear();}
 bool idle() const { return active_.empty(); }
};
}
