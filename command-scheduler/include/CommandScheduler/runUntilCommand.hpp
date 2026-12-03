#pragma once

#include "command.hpp"
#include <functional>

class RunUntilCommand : public Command
{
public:
   RunUntilCommand(Command *inner,
                   std::function<bool()> condition)
       : inner(inner), condition(std::move(condition))
   {
   }

   void initialize() override
   {
      if (inner && !inner->isScheduled())
      {
         inner->schedule();
      }
   }

   void tick() override
   {
      // nothing — inner command is managed by scheduler
   }

   void end(bool interrupted) override
   {
      if (inner && inner->isScheduled())
      {
         inner->interrupt();
      }
   }

   void endAll(bool interrupted) override
   {
      end(interrupted);
   }

   bool isFinished() override
   {
      return !condition();
   }

   CancelBehaviour getCancelBehaviour() override
   {
      return inner->getCancelBehaviour();
   }

   std::vector<Subsystem *> getRequirements() override
   {
      return inner->getRequirements();
   }

private:
   Command *inner;
   std::function<bool()> condition;
};