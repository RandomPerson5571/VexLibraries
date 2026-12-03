#include "command.hpp"

class InSequence : public Command
{
public:
   InSequence(std::initializer_list<Command *> cmds)
   {
      for (auto *c : cmds)
      {
         commands.push_back(c);
      }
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
      if (!commands.empty())
      {
         commands.front()->initialize();
      }

      onStart();
   }

   InSequence &then(Command *c)
   {
      commands.emplace_back(c);
      return *this;
   }

   InSequence &repeat(uint8_t times)
   {
      if (!commands.empty())
      {
         for (Command *c : commands)
         {
            c->initialize();
         }
      }
      all_finished = false;
      return *this;
   }

private:
   bool all_finished = false;

   std::vector<Command *> commands;
};
