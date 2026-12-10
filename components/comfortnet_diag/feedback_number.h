#pragma once

#include "esphome/components/number/number.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"

namespace esphome {
namespace comfortnet_diag {

class FeedbackNumber : public number::Number, public Component {
 public:
  Trigger<float> *get_set_trigger() const { return set_trigger_; }
  void set_optimistic(bool optimistic) { optimistic_ = optimistic; }

 protected:
  void control(float value) override {
    set_trigger_->trigger(value);
    if (optimistic_) publish_state(value);
  }

  bool optimistic_{true};
  Trigger<float> *set_trigger_{new Trigger<float>()};
};

}  // namespace comfortnet_diag
}  // namespace esphome
