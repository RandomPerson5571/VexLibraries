#pragma once

#include "command.hpp"
#include <vector>
#include <functional>

class TriggerQueue
{
public:
   static TriggerQueue &getInstance()
   {
      static TriggerQueue instance;
      return instance;
   }

   void poll()
   {
      for (auto &trigger : triggers)
      {
         trigger();
      }
   }

   void addTrigger(std::function<void()> trigger)
   {
      triggers.push_back(std::move(trigger));
   }

   void clear()
   {
      triggers.clear();
   }

private:
   std::vector<std::function<void()>> triggers;
   TriggerQueue() = default;
};