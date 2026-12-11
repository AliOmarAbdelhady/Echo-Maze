#include "wall_classifier.h"

namespace echomaze {
namespace core {

proto::CellObsMsg WallClassifier::classify(IRange &range, int16_t cellX, int16_t cellY, uint8_t heading) const {
    proto::CellObsMsg obs;
    obs.cell_x = cellX;
    obs.cell_y = cellY;
    obs.heading = heading;

    int16_t frontMm = 0, leftMm = 0, rightMm = 0;
    bool frontValid = false, leftValid = false, rightValid = false;

    range.getFrontSonar(frontMm, frontValid);
    range.getLeftSonar(leftMm, leftValid);
    range.getRightSonar(rightMm, rightValid);

    uint8_t walls = 0;

    // Left wall detection (nominal 100mm in 35cm cell); >SIDE_GRAZE_UNKNOWN_MM on a flank is a
    // corner-post graze, not this cell's wall: UNKNOWN (no evidence), same rule as finish().
    if (!leftValid || leftMm <= 0) {
        walls |= UNKNOWN_LEFT;
        obs.confidence_left = 0;
    } else if (leftMm <= sideThresholdMm_) {
        if (leftMm > SIDE_GRAZE_UNKNOWN_MM) {
            walls |= UNKNOWN_LEFT;
            obs.confidence_left = 0;
        } else {
            walls |= WALL_LEFT;
            obs.confidence_left = (leftMm <= 150) ? 100 : static_cast<uint8_t>(80 + ((sideThresholdMm_ - leftMm) * 20) / 70);
        }
    } else {
        obs.confidence_left = 0;
    }

    // Front wall detection
    if (!frontValid || frontMm <= 0) {
        walls |= UNKNOWN_FRONT;
        obs.confidence_front = 0;
    } else if (frontMm <= frontThresholdMm_) {
        walls |= WALL_FRONT;
        obs.confidence_front = (frontMm <= 150) ? 100 : static_cast<uint8_t>(80 + ((frontThresholdMm_ - frontMm) * 20) / 70);
    } else {
        obs.confidence_front = 0;
    }

    // Right wall detection (nominal 100mm in 35cm cell); graze rule as for the left side.
    if (!rightValid || rightMm <= 0) {
        walls |= UNKNOWN_RIGHT;
        obs.confidence_right = 0;
    } else if (rightMm <= sideThresholdMm_) {
        if (rightMm > SIDE_GRAZE_UNKNOWN_MM) {
            walls |= UNKNOWN_RIGHT;
            obs.confidence_right = 0;
        } else {
            walls |= WALL_RIGHT;
            obs.confidence_right = (rightMm <= 150) ? 100 : static_cast<uint8_t>(80 + ((sideThresholdMm_ - rightMm) * 20) / 70);
        }
    } else {
        obs.confidence_right = 0;
    }

    obs.walls = walls;
    return obs;
}

uint8_t WallClassifier::wallConfidence(int16_t mm, int16_t thresholdMm) {
    return (mm <= 150) ? 100 : static_cast<uint8_t>(80 + ((thresholdMm - mm) * 20) / 70);
}

void WallObservation::reset() {
    front_.n = left_.n = right_.n = 0;
    samples_ = 0;
}

void WallObservation::push(Side &s, int16_t mm, bool valid) {
    if (!valid || mm <= 0 || s.n >= MAX_SAMPLES) return;
    s.mm[s.n++] = mm;
}

void WallObservation::addSample(IRange &range) {
    int16_t mm = 0;
    bool valid = false;
    range.getFrontSonar(mm, valid);
    push(front_, mm, valid);
    range.getLeftSonar(mm, valid);
    push(left_, mm, valid);
    range.getRightSonar(mm, valid);
    push(right_, mm, valid);
    if (samples_ < 255) ++samples_;
}

bool WallObservation::sufficient(uint8_t minValid) const {
    return front_.n >= minValid && left_.n >= minValid && right_.n >= minValid;
}

int16_t WallObservation::median(const Side &s) {
    int16_t tmp[MAX_SAMPLES];
    for (uint8_t i = 0; i < s.n; ++i) tmp[i] = s.mm[i];
    for (uint8_t i = 1; i < s.n; ++i) { // insertion sort, n <= 16
        int16_t v = tmp[i];
        int j = i - 1;
        while (j >= 0 && tmp[j] > v) { tmp[j + 1] = tmp[j]; --j; }
        tmp[j + 1] = v;
    }
    return (s.n % 2) ? tmp[s.n / 2]
                     : static_cast<int16_t>((tmp[s.n / 2 - 1] + tmp[s.n / 2]) / 2);
}

uint8_t WallObservation::countAtMost(const Side &s, int16_t thresholdMm) {
    uint8_t c = 0;
    for (uint8_t i = 0; i < s.n; ++i) if (s.mm[i] <= thresholdMm) ++c;
    return c;
}

proto::CellObsMsg WallObservation::finish(const WallClassifier &cls, int16_t cellX, int16_t cellY,
                                          uint8_t heading, uint8_t unknownBelow) const {
    proto::CellObsMsg obs;
    obs.cell_x = cellX;
    obs.cell_y = cellY;
    obs.heading = heading;
    uint8_t walls = 0;

    auto classifySide = [&](const Side &s, int16_t threshold, uint8_t wallBit, uint8_t unknownBit,
                            uint8_t &confidence, bool isFlank) {
        if (s.n < unknownBelow) {
            walls |= unknownBit;
            confidence = 0;
            return;
        }
        const int16_t med = median(s);
        if (countAtMost(s, threshold) * 2 > s.n) { // majority of valid readings
            if (isFlank && med > WallClassifier::SIDE_GRAZE_UNKNOWN_MM) {
                // 180-220 mm flank echoes are corner-post grazes from beyond this cell's
                // edge, not this cell's wall: no evidence (UNKNOWN), never a WALL bit.
                walls |= unknownBit;
                confidence = 0;
                return;
            }
            walls |= wallBit;
            confidence = WallClassifier::wallConfidence(med < threshold ? med : threshold, threshold);
        } else {
            confidence = 0;
        }
    };
    classifySide(left_, cls.sideThresholdMm(), WallClassifier::WALL_LEFT, WallClassifier::UNKNOWN_LEFT,
                 obs.confidence_left, true);
    classifySide(front_, cls.frontThresholdMm(), WallClassifier::WALL_FRONT, WallClassifier::UNKNOWN_FRONT,
                 obs.confidence_front, false);
    classifySide(right_, cls.sideThresholdMm(), WallClassifier::WALL_RIGHT, WallClassifier::UNKNOWN_RIGHT,
                 obs.confidence_right, true);
    obs.walls = walls;
    return obs;
}

} // namespace core
} // namespace echomaze
