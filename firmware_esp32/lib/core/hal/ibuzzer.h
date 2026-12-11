#ifndef ECHOMAZE_HAL_IBUZZER_H
#define ECHOMAZE_HAL_IBUZZER_H

namespace echomaze {
namespace core {

/**
 * Horn output: a 5 V ACTIVE buzzer (internal oscillator, sounds from plain DC) switched by an NPN
 * transistor. setOn(true) = sound, setOn(false) = silent. No tone generation here.
 */
class IBuzzer {
public:
    virtual ~IBuzzer() = default;
    virtual void setOn(bool on) = 0;
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_HAL_IBUZZER_H
