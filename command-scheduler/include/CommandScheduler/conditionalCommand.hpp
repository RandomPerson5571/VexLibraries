#include "command.hpp"

class ConditionalCommand : public Command
{
public:
   ConditionalCommand(std::initializer_list<Command *> cmds, std::function<bool()> fn)
   {
      for (auto *c : cmds)
      {
         commands.push_back(c);
      }

      checkCondition = fn;
   }

   void tick() override
   {
      if (commands.empty())
         return;

      Command *current = commands.front();

      current->tick();

      if (current->isFinished() || current->isTimedOut())
      {
         current->end();
         commands.erase(commands.begin());

         if (!commands.empty())
         {
            commands.front()->initialize();
         }
      }
   }

   void end(bool interrupted = false) override
   {
      for (auto &command : commands)
      {
         command->end();
      }

      if (!interrupted)
         onStop();
   }

   bool isFinished() override
   {
      for (auto &command : commands)
      {
         if (!command->isFinished() || !command->isTimedOut())
            return false;
      }
      return true;
   }

   void initialize() override
   {
      if (!checkCondition())
      {
         all_finished = true;
         return;
      }

      if (!commands.empty())
      {
         commands.front()->initialize();
      }

      onStart();
   }

private:
   bool all_finished = false;

   std::vector<Command *> commands;

   std::function<bool()> checkCondition;
};
