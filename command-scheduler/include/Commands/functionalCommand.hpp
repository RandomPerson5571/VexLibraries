#pragma once

#include "command.hpp"
#include "globals/robotState.hpp"
#include <cstring>
#include <functional>
#include <vector>

class InstantCommand : public Command
{
public:
   InstantCommand(const char *name) : cmdName(name) {}

   void initialize() override { done = false; }
   void tick() override { done = true; }
   void end(bool = false) override {}
   void endAll(bool = false) override {}
   bool isFinished() override { return done; }
   CancelBehaviour getCancelBehaviour() override { return CancelBehaviour::INTERRUPTIBLE; }
   std::vector<Subsystem *> getRequirements() override { return {}; }
   const char *getName() const override { return cmdName; }

private:
   const char *cmdName;
   bool done = false;
};

class TimedDriveCommand : public Command
{
public:
   TimedDriveCommand(const char *name, int fwd, int turn, uint32_t durationMs)
       : cmdName(name), fwd(fwd), turn(turn), durationMs(durationMs) {}

   void configure(int newFwd, int newTurn, uint32_t newDurationMs)
   {
      fwd = newFwd;
      turn = newTurn;
      durationMs = newDurationMs;
   }

   void initialize() override
   {
      startMs = pros::millis();
      auto &left = RobotState::leftDrive();
      auto &right = RobotState::rightDrive();
      left.move(fwd - turn);
      right.move(fwd + turn);
   }

   void tick() override {}

   void end(bool = false) override
   {
      RobotState::leftDrive().brake();
      RobotState::rightDrive().brake();
   }

   void endAll(bool interrupted = false) override { end(interrupted); }

   bool isFinished() override { return (pros::millis() - startMs) >= durationMs; }

   CancelBehaviour getCancelBehaviour() override { return CancelBehaviour::INTERRUPTIBLE; }
   std::vector<Subsystem *> getRequirements() override { return {}; }
   const char *getName() const override { return cmdName; }

private:
   const char *cmdName;
   int fwd;
   int turn;
   uint32_t durationMs;
   uint32_t startMs = 0;
};

class SequentialCommand : public Command
{
public:
   SequentialCommand(const char *name, std::initializer_list<Command *> cmds) : cmdName(name)
   {
      for (Command *c : cmds)
         commands.push_back(c);
   }

   void initialize() override
   {
      index = 0;
      for (Command *c : commands)
         c->reset();
      if (!commands.empty())
         commands[0]->initialize();
   }

   void tick() override
   {
      if (commands.empty() || index >= commands.size())
         return;

      Command *current = commands[index];
      current->tick();

      if (current->isFinished() || current->isTimedOut())
      {
         current->end(false);
         ++index;
         if (index < commands.size())
            commands[index]->initialize();
      }
   }

   void end(bool interrupted = false) override
   {
      for (size_t i = index; i < commands.size(); ++i)
         commands[i]->end(interrupted);
   }

   void endAll(bool interrupted = false) override { end(interrupted); }

   bool isFinished() override { return index >= commands.size(); }

   CancelBehaviour getCancelBehaviour() override { return CancelBehaviour::INTERRUPTIBLE; }
   std::vector<Subsystem *> getRequirements() override { return {}; }
   const char *getName() const override { return cmdName; }

private:
   const char *cmdName;
   std::vector<Command *> commands;
   size_t index = 0;
};
