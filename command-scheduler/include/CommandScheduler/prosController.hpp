#pragma once

#include "triggers.hpp"
#include "commandScheduler.hpp"

class ProsController : public pros::Controller
{
public:
   explicit ProsController(const pros::controller_id_e_t controller) : Controller(controller) {}

   Trigger *getTrigger(pros::controller_digital_e_t button)
   {
      return new Trigger([this, button]()
                         { return this->get_digital(button); });
   }
};