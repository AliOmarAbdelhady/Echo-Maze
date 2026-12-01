#ifndef ECHOMAZE_CORE_WALL_CLASSIFIER_H
#define ECHOMAZE_CORE_WALL_CLASSIFIER_H

#include <stdint.h>
#include "proto/messages.h"
#include "hal/irange.h"

namespace echomaze {
namespace core {

class WallClassifier {
public:
    static constexpr int16_t FRONT_WALL_THRESHOLD_MM = 220; // mm
    static constexpr int16_t SIDE_WALL_THRESHOLD_MM  = 220; // mm (100mm nominal in 35cm cell)
    // A flank wall beside this cell reads ~100 mm centred and <= ~170 mm even with heavy
    // lateral slip. Echoes of 180-220 mm are corner-post grazes from beyond this cell's
    // edge (browser soak 2026-11-17: wrong WALL bit at H(3,0) with lateral slip x=0.185 m):
    // classify them UNKNOWN so the brain records no map evidence from a graze.
    // CALIBRATE ON THE REAL ROBOT together with SIDE_WALL_THRESHOLD_MM (hardware/BRINGUP.md).
    static constexpr int16_t SIDE_GRAZE_UNKNOWN_MM = 170;

    static constexpr uint8_t WALL_LEFT  = 1u << 0;
    static constexpr uint8_t WALL_FRONT = 1u << 1;
    static constexpr uint8_t WALL_RIGHT = 1u << 2;
    // Additive flags (bits 3..5): side could not be classified (too few valid readings).
    static constexpr uint8_t UNKNOWN_LEFT  = 1u << 3;
    static constexpr uint8_t UNKNOWN_FRONT = 1u << 4;
    static constexpr uint8_t UNKNOWN_RIGHT = 1u << 5;

    WallClassifier()
        : frontThresholdMm_(FRONT_WALL_THRESHOLD_MM),
          sideThresholdMm_(SIDE_WALL_THRESHOLD_MM) {}

    void setThresholds(int16_t frontMm, int16_t sideMm) {
        frontThresholdMm_ = frontMm;
        sideThresholdMm_ = sideMm;
    }

    /**
     * Classifies walls at the current robot position using 3x HC-SR04 sonar.
     * @param range HAL range interface
     * @param cellX Current X coordinate in maze grid
     * @param cellY Current Y coordinate in maze grid
     * @param heading ARM-relative nearest cardinal index (0..3), increasing CCW
     * @return Fully populated CellObsMsg
     */
    proto::CellObsMsg classify(IRange &range, int16_t cellX, int16_t cellY, uint8_t heading) const;

    int16_t frontThresholdMm() const { return frontThresholdMm_; }
    int16_t sideThresholdMm() const { return sideThresholdMm_; }

    /** Confidence 0..100 for a wall at `mm` against `thresholdMm`. */
    static uint8_t wallConfidence(int16_t mm, int16_t thresholdMm);

private:
    int16_t frontThresholdMm_;
    int16_t sideThresholdMm_;
};

/**
 * Collects several sonar cycles and classifies walls from their median.
 * Invalid/dropout readings are ignored; a wall needs a majority of the valid
 * readings; a side with fewer than `unknownBelow` valid readings is UNKNOWN.
 */
class WallObservation {
public:
    static constexpr size_t MAX_SAMPLES = 16;

    WallObservation() { reset(); }
    void reset();
    void addSample(IRange &range);
    uint8_t sampleCount() const { return samples_; }
    /** True once every side has at least `minValid` valid readings. */
    bool sufficient(uint8_t minValid) const;
    proto::CellObsMsg finish(const WallClassifier &cls, int16_t cellX, int16_t cellY,
                             uint8_t heading, uint8_t unknownBelow) const;

private:
    struct Side {
        int16_t mm[MAX_SAMPLES];
        uint8_t n;
    };
    static void push(Side &s, int16_t mm, bool valid);
    static int16_t median(const Side &s);
    static uint8_t countAtMost(const Side &s, int16_t thresholdMm);

    Side front_, left_, right_;
    uint8_t samples_;
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_CORE_WALL_CLASSIFIER_H
