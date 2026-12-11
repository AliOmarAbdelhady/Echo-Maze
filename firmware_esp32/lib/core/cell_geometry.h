#ifndef ECHOMAZE_CELL_GEOMETRY_H
#define ECHOMAZE_CELL_GEOMETRY_H

#include <stdint.h>

#include "robot_config.h"

namespace echomaze {
namespace core {
namespace geom {

/**
 * Runtime maze cell geometry (protocol v2.3 SET_GEOMETRY). robot_config.h holds the reference maze (350 mm inside,
 * 365 mm pitch); the owner's maze replaces it at runtime and every distance below follows:
 *   - one FWD_CELL travels one pitch (cruise time = pitch / CRUISE_SPEED_MM_S);
 *   - a centred robot is (inner - chassis) / 2 from each wall, front and sides alike.
 * Limits: the 250 x 150 mm chassis pivots inside a 292 mm circle (inner >= 300), the side sonars' wall band ends
 * near a 225 mm gap (inner <= 600); a wall is 3..50 mm thick. Written by the comms task under the state-machine
 * mutex, read by the control task under the same mutex.
 */
constexpr int16_t MIN_INNER_MM = 300;
constexpr int16_t MAX_INNER_MM = 600;
constexpr int16_t MIN_WALL_MM = 3;
constexpr int16_t MAX_WALL_MM = 50;

struct CellGeometry {
    int16_t innerMm;
    int16_t pitchMm;
};

inline CellGeometry &current() {
    static CellGeometry g{config::CELL_INNER_MM, config::CELL_LENGTH_MM};
    return g;
}

inline bool valid(int16_t innerMm, int16_t pitchMm) {
    const int wall = static_cast<int>(pitchMm) - static_cast<int>(innerMm);
    return innerMm >= MIN_INNER_MM && innerMm <= MAX_INNER_MM && wall >= MIN_WALL_MM && wall <= MAX_WALL_MM;
}

/** Applies a new geometry; false (nothing changed) when it is outside the limits. */
inline bool set(int16_t innerMm, int16_t pitchMm) {
    if (!valid(innerMm, pitchMm)) return false;
    current() = CellGeometry{innerMm, pitchMm};
    return true;
}

inline void reset() { current() = CellGeometry{config::CELL_INNER_MM, config::CELL_LENGTH_MM}; }

inline int16_t cellLengthMm() { return current().pitchMm; }
inline int16_t cellInnerMm() { return current().innerMm; }
/** Change of the chassis-to-wall gap against the reference maze. */
inline int16_t gapShiftMm() { return static_cast<int16_t>((current().innerMm - config::CELL_INNER_MM) / 2); }
inline int16_t frontStopMm() { return static_cast<int16_t>(config::FRONT_STOP_MM + gapShiftMm()); }
inline int16_t fwdAlignTargetMm() { return static_cast<int16_t>(frontStopMm() - config::FWD_SONAR_READING_BIAS_MM); }
inline int16_t fwdAlignDeadzoneEstMm() { return static_cast<int16_t>(fwdAlignTargetMm() + 20); }
inline int16_t frontGateWindowMm() { return static_cast<int16_t>(current().pitchMm / 2); }
inline int16_t sideCenterTargetMm() { return static_cast<int16_t>((current().innerMm - config::CHASSIS_WIDTH_MM) / 2); }
inline uint32_t cellMs() {
    return (static_cast<uint32_t>(current().pitchMm) * 1000u + config::CRUISE_SPEED_MM_S / 2) / config::CRUISE_SPEED_MM_S;
}

} // namespace geom
} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_CELL_GEOMETRY_H
