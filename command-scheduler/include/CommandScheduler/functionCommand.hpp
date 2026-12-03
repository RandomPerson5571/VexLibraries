#pragma once

#include "command.hpp"
#include <functional>

class RunWhileCommand : public Command
{
public:
   RunWhileCommand(std::function<void()> toRun,
                   std::function<bool()> condition,
                   std::vector<Subsystem *> requirements = {},
                   CancelBehaviour behaviour = CancelBehaviour::INTERRUPTIBLE)
       : toRunFn(std::move(toRun)),
         conditionFn(std::move(condition)),
         requirements(std::move(requirements)),
         cancelBehaviour(behaviour)
   {
   }

   void initialize() override
   {
      // Nothing required by default
   }

   void tick() override
   {
      toRunFn();
   }

   void end(bool interrupted) override
   {
      // Optional: stop motors, etc. (user can override via lambda if needed)
   }

   void endAll(bool interrupted) override
   {
      end(interrupted);
   }

   bool isFinished() override
   {
      return !conditionFn(); // finish when condition becomes false
   }

   CancelBehaviour getCancelBehaviour() override
   {
      return cancelBehaviour;
   }

   std::vector<Subsystem *> getRequirements() override
   {
      return requirements;
   }

private:
   std::function<void()> toRunFn;
   std::function<bool()> conditionFn;

   std::vector<Subsystem *> requirements;
   CancelBehaviour cancelBehaviour;
};