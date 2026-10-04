#pragma once

#include "command.hpp"
#include "subsystem.hpp"
#include <vector>
#include <algorithm>
#include <unordered_map>

class CommandScheduler
{
public:
   static CommandScheduler &getInstance()
   {
      static CommandScheduler instance;
      return instance;
   }

   void registerSubsystem(Subsystem *subsys, Command *default_cmd)
   {
      if (subsys && default_cmd)
         registeredSubsystems[subsys] = default_cmd;
   }

   void schedule(Command *c)
   {
      if (!c)
         return;

      if (isScheduled(c))
         return;

      if (status == Status::RUNNING)
      {
         pendingSchedule.push_back(c);
         return;
      }

      auto requirements = c->getRequirements();

      // Collect conflicting commands
      std::vector<Command *> conflicts;

      for (auto *req : requirements)
      {
         auto it = currentRequirements.find(req);
         if (it != currentRequirements.end() && it->second)
         {
            conflicts.push_back(it->second);
         }
      }

      // Check if ALL conflicts are interruptible
      for (auto *conflict : conflicts)
      {
         if (conflict->getCancelBehaviour() == Command::CancelBehaviour::NONINTERRUPTIBLE)
         {
            return; // abort scheduling entirely
         }
      }

      // All are interruptible → cancel them
      for (auto *conflict : conflicts)
      {
         cancel(conflict);
      }

      // Claim requirements
      for (auto *req : requirements)
      {
         currentRequirements[req] = c;
      }

      c->reset();
      activeCommands.push_back(c);
   }

   void cancel(Command *c)
   {
      if (!c)
         return;

      if (status == Status::RUNNING)
      {
         pendingCancel.push_back(c);
         return;
      }

      auto it = std::find(activeCommands.begin(), activeCommands.end(), c);

      if (it != activeCommands.end())
      {
         cleanupRequirements(*it);

         (*it)->interrupt();
         activeCommands.erase(it);
      }
   }

   bool isScheduled(Command *c) const
   {
      return std::find(activeCommands.begin(), activeCommands.end(), c) != activeCommands.end() || std::find(pendingSchedule.begin(), pendingSchedule.end(), c) != pendingSchedule.end();
   }

   const std::vector<Command *> &getActiveCommands() const { return activeCommands; }

   void tick()
   {
      status = Status::RUNNING;

      // Run active commands
      for (auto it = activeCommands.begin(); it != activeCommands.end();)
      {
         Command *cmd = *it;

         cmd->run();

         if (cmd->isFinished())
         {
            cleanupRequirements(cmd);

            cmd->end(false);

            it = activeCommands.erase(it);
         }
         else
         {
            ++it;
         }
      }

      status = Status::UPDATING_QUEUE;

      // Apply queued schedules
      auto pending = std::move(pendingSchedule);
      pendingSchedule.clear();

      for (auto *cmd : pending)
         schedule(cmd);

      // Apply queued cancels
      auto cancelList = std::move(pendingCancel);
      pendingCancel.clear();

      for (auto *cmd : cancelList)
         cancel(cmd);

      pendingCancel.clear();

      scheduleDefaults();

      status = Status::IDLE;
   }

private:
   CommandScheduler() = default;

   void cleanupRequirements(Command *cmd)
   {
      auto requirements = cmd->getRequirements();

      for (auto *req : requirements)
      {
         auto it = currentRequirements.find(req);
         if (it != currentRequirements.end() && it->second == cmd)
         {
            currentRequirements.erase(it);
         }
      }
   }

   void scheduleDefaults()
   {
      for (auto &[subsystem, default_cmd] : registeredSubsystems)
      {
         if (!subsystem || !default_cmd)
            continue;

         if (!currentRequirements.contains(subsystem))
         {
            if (!isScheduled(default_cmd))
            {
               schedule(default_cmd);
            }
         }
      }
   }

private:
   enum class Status
   {
      IDLE,
      RUNNING,
      UPDATING_QUEUE
   };

   Status status = Status::IDLE;

   std::vector<Command *> activeCommands;
   std::vector<Command *> pendingSchedule;
   std::vector<Command *> pendingCancel;

   std::unordered_map<Subsystem *, Command *> registeredSubsystems;
   std::unordered_map<Subsystem *, Command *> currentRequirements;
};