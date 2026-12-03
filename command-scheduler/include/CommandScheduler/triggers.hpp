#pragma once

#include "commandScheduler.hpp"
#include "triggerQueue.hpp"

class Trigger
{
public:
   Trigger(std::function<bool()> cond)
       : condition(std::move(cond)), queue(TriggerQueue::getInstance())
   {
   }

   Trigger &onTrue(Command *command)
   {
      queue.addTrigger([cond = condition, prev = condition(), command]() mutable
                       {
         bool current = cond();

         if (!prev && current) {
            command->schedule();
         }

         prev = current; });

      return *this;
   }

   Trigger &whileTrue(Command *command)
   {
      queue.addTrigger([cond = condition, prev = condition(), command]() mutable
                       {
         bool current = cond();

         if (!prev && current) {
            command->schedule();
         } else if (prev && !current) {
            command->interrupt();
         }

         prev = current; });

      return *this;
   }

   Trigger &whileFalse(Command *command)
   {
      queue.addTrigger([cond = condition, prev = condition(), command]() mutable
                       {
         bool current = cond();

         if (prev && !current) {
            command->schedule();
         } else if (!prev && current) {
            command->interrupt();
         }

         prev = current; });

      return *this;
   }

   Trigger &onFalse(Command *command)
   {
      queue.addTrigger([cond = condition, prev = condition(), command]() mutable
                       {
         bool current = cond();

         if (prev && !current) {
            command->schedule();
         }

         prev = current; });

      return *this;
   }

   Trigger &toggleOnTrue(Command *command)
   {
      queue.addTrigger([cond = condition, prev = condition(), command]() mutable
                       {
         bool current = cond();

         if (!prev && current) {
            if (command->isScheduled()) {
               command->interrupt();
            } else {
               command->schedule();
            }
         }

         prev = current; });

      return *this;
   }

   Trigger &toggleOnFalse(Command *command)
   {
      queue.addTrigger([cond = condition, prev = condition(), command]() mutable
                       {
         bool current = cond();

         if (prev && !current) {
            if (command->isScheduled()) {
               command->interrupt();
            } else {
               command->schedule();
            }
         }

         prev = current; });

      return *this;
   }

   Trigger withOther(const Trigger &other) const
   {
      auto lhs = condition;
      auto rhs = other.condition;

      return Trigger([lhs, rhs]()
                     { return lhs() && rhs(); });
   }

   Trigger orOther(const Trigger &other) const
   {
      auto lhs = condition;
      auto rhs = other.condition;

      return Trigger([lhs, rhs]()
                     { return lhs() || rhs(); });
   }

   Trigger notOther() const
   {
      auto cond = condition;

      return Trigger([cond]()
                     { return !cond(); });
   }

private:
   std::function<bool()> condition;
   TriggerQueue &queue;
};