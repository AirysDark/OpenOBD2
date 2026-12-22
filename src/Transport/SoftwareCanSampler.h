#ifndef OPENOBD2_SOFTWARECANSAMPLER_H
#define OPENOBD2_SOFTWARECANSAMPLER_H

#include <stdint.h>
#include "SoftwareCanDecoder.h"
#include "SoftwareCanTiming.h"

namespace openobd2 {

// Timestamp gate for a hardware-specific sampler. The caller detects the SOF
// edge, calls begin() with its timer tick, then calls acceptSample() with the
// GPIO level and timestamp for each scheduled sample. This class neither
// reads GPIO nor schedules interrupts; the caller must do both accurately.
class SoftwareCanSampler {
public:
  SoftwareCanSampler() : nextSampleTick_(0), bitTicks_(0), toleranceTicks_(0),
                         active_(false) {}

  bool begin(const SoftwareCanTiming& timing, uint32_t sofEdgeTick,
             uint16_t toleranceTicks) {
    reset();
    if (!timing.configured() || toleranceTicks >= timing.sampleTicks() ||
        toleranceTicks >= timing.bitTicks() / 2U) return false;
    bitTicks_ = timing.bitTicks();
    toleranceTicks_ = toleranceTicks;
    nextSampleTick_ = sofEdgeTick + timing.sampleTicks();
    active_ = true;
    return true;
  }

  // Accept only a sample timestamp within +/- tolerance of the deadline.
  // A missed/late sample stops capture so a timing slip cannot silently
  // corrupt a frame. Returns false for an inactive sampler, bad timestamp,
  // invalid logic level, or collector overflow.
  bool acceptSample(uint32_t timestamp, uint8_t level,
                    SoftwareCanFrameBuffer& buffer) {
    if (!active_ || level > 1) {
      reset();
      return false;
    }
    const int32_t delta = static_cast<int32_t>(timestamp - nextSampleTick_);
    if (delta > static_cast<int32_t>(toleranceTicks_) ||
        delta < -static_cast<int32_t>(toleranceTicks_)) {
      reset();
      return false;
    }
    if (!buffer.pushBit(level)) {
      reset();
      return false;
    }
    nextSampleTick_ += bitTicks_;
    return true;
  }

  void reset() {
    nextSampleTick_ = 0;
    bitTicks_ = 0;
    toleranceTicks_ = 0;
    active_ = false;
  }

  bool active() const { return active_; }
  uint32_t nextSampleTick() const { return nextSampleTick_; }

private:
  uint32_t nextSampleTick_;
  uint16_t bitTicks_;
  uint16_t toleranceTicks_;
  bool active_;
};

}  // namespace openobd2
#endif
