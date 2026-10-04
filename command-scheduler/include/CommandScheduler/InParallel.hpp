#include "command.hpp"

class InParallel : public Command
{
public:
   InParallel(std::initializer_list<Command *> cmds)
   {
      for (auto *c : cmds)
      {
         this->commands.emplace_back(c, false);
      }
   }

   void tick() override
   {
      for (auto &command : commands)
      {
         if (!command.second)
            continue;

         Command *current = command.first;
         current->tick();

         if (current->isFinished() || current->isTimedOut())
         {
            current->end();
            command.second = false;
         }
      }
   }

   void end(bool interrupted = false) override
   {
      for (std::pair<Command *, bool> pair : commands)
      {
         pair.first->end();
         pair.second = false;
      }

      if (!interrupted)
         onStop();
   }

   bool isFinished() override
   {
      for (auto &cmd : commands)
      {
         if (cmd.second)
            return false;
      }
      return true;
   }

   void initialize() override
   {
      if (!commands.empty())
      {
         for (auto &pair : commands)
         {
            pair.first->initialize();
            pair.second = true;
         }
      }

      onStart();
   }

   InParallel &repeat(uint8_t times)
   {
      if (!commands.empty())
      {
         for (auto &[command, isRunning] : commands)
         {
            command->initialize();
            isRunning = true;
         }
      }
      all_finished = false;
      return *this;
   }

private:
   bool all_finished = false;

   std::vector<std::pair<Command *, bool>> commands;
};