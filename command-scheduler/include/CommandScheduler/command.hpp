#pragma once

#include "api.h"
#include "subsystem.hpp"
#include <functional>
#include <cstdint>

class Command
{
public:
   enum class CancelBehaviour
   {
      INTERRUPTIBLE,
      NONINTERRUPTIBLE,
   };

   virtual ~Command() = default;

   virtual void initialize() = 0;
   virtual void tick() = 0;
   virtual void end(bool interrupted = false) = 0;
   virtual void endAll(bool interrupted = false) = 0;
   virtual bool isFinished() = 0;

   // virtual bool printDebug() =0;

   virtual CancelBehaviour getCancelBehaviour() = 0;

   virtual std::vector<Subsystem *> getRequirements() = 0;

   virtual const char *getName() const { return "Command"; }

   void schedule()
   {
      CommandScheduler &scheduler = CommandScheduler::getInstance();
      scheduler.schedule(this);
   }

   void run()
   {
      if (finished)
         return;

      if (!initialized)
      {
         initialize();
         setStartTime();
         onStartFn();
         initialized = true;
      }

      tick();

      if (isFinished() || isTimedOut())
      {
         finished = true;
      }
   }

   void interrupt()
   {
      if (!finished)
      {
         end(true);
         finished = true;
      }
   }

   Command &onStart(std::function<void()> fn = []() {})
   {
      onStartFn = fn;
      return *this;
   }

   Command &onStop(std::function<void()> fn = []() {})
   {
      onStopFn = fn;
      return *this;
   }

   Command &withTimeout(uint32_t ms)
   {
      timeout = ms;
      hasTimeout = true;
      return *this;
   }

   bool isTimedOut() const
   {
      if (!hasTimeout || !started)
         return false;
      return (getCurrentTime() - start_time) >= timeout;
   }

   bool isScheduled()
   {
      CommandScheduler &instance = CommandScheduler::getInstance();
      return instance.isScheduled(this);
   }

   bool isInitialized() const { return initialized; }
   bool isCompleted() const { return finished; }
   bool isRunning() const { return initialized && !finished; }

   void reset()
   {
      initialized = false;
      finished = false;
      started = false;
      start_time = 0;
   }

protected:
   void setStartTime()
   {
      start_time = pros::millis();
      started = true;
   }

   uint32_t getCurrentTime() const
   {
      return pros::millis();
   }

private:
   // Hooks
   std::function<void()> onStartFn = []() {};
   std::function<void()> onStopFn = []() {};

   // Timing
   uint32_t start_time = 0;
   uint32_t timeout = 0;
   bool hasTimeout = false;
   bool started = false;

   // Lifecycle state
   bool initialized = false;
   bool finished = false;
};