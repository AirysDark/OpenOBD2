#ifndef OPENOBD2_SOFTWARECANTIMING_H
#define OPENOBD2_SOFTWARECANTIMING_H

#include <stdint.h>

namespace openobd2 {

// Integer timer-tick plan for a future software CAN sampling backend.
// This class does not access GPIO, capture edges, or recover clock phase.
// Callers must use a timer/capture source whose timing resolution and latency
// are suitable for the selected bitrate; a valid plan is not proof that a
// particular Arduino can receive live CAN reliably.
class SoftwareCanTiming {
public:
  SoftwareCanTiming()
      : timerHz_(0), bitrate_(0), bitTicks_(0), sampleTicks_(0),
        samplePointPermille_(0), configured_(false) {}

  // samplePointPermille is the bit-period fraction at which a receiver would
  // sample, expressed in thousandths (750 = 75%). Restrict it to a practical
  // classic-CAN range and require at least eight timer ticks per bit.
  bool configure(uint32_t timerHz, uint32_t bitrate,
                 uint16_t samplePointPermille = 750) {
    reset();
    if (timerHz == 0 || bitrate == 0 ||
        samplePointPermille < 500 || samplePointPermille > 875)
      return false;

    const uint32_t ticks =
        static_cast<uint32_t>((static_cast<uint64_t>(timerHz) +
                               bitrate / 2U) / bitrate);
    if (ticks < 8 || ticks > 0xFFFFU) return false;

    const uint32_t sample =
        static_cast<uint32_t>((static_cast<uint64_t>(ticks) *
                               samplePointPermille + 500U) / 1000U);
    if (sample == 0 || sample >= ticks) return false;

    timerHz_ = timerHz;
    bitrate_ = bitrate;
    bitTicks_ = static_cast<uint16_t>(ticks);
    sampleTicks_ = static_cast<uint16_t>(sample);
    samplePointPermille_ = samplePointPermille;
    configured_ = true;
    return true;
  }

  void reset() {
    timerHz_ = 0;
    bitrate_ = 0;
    bitTicks_ = 0;
    sampleTicks_ = 0;
    samplePointPermille_ = 0;
    configured_ = false;
  }

  bool configured() const { return configured_; }
  uint32_t timerHz() const { return timerHz_; }
  uint32_t bitrate() const { return bitrate_; }
  uint16_t bitTicks() const { return bitTicks_; }
  uint16_t sampleTicks() const { return sampleTicks_; }
  uint16_t samplePointPermille() const { return samplePointPermille_; }

private:
  uint32_t timerHz_;
  uint32_t bitrate_;
  uint16_t bitTicks_;
  uint16_t sampleTicks_;
  uint16_t samplePointPermille_;
  bool configured_;
};

}  // namespace openobd2
#endif
