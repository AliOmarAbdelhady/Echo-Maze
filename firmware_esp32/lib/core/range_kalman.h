#ifndef ECHOMAZE_CORE_RANGE_KALMAN_H
#define ECHOMAZE_CORE_RANGE_KALMAN_H

#include <cmath>
#include <stdint.h>

namespace echomaze {
namespace core {

/**
 * Scalar random-walk Kalman filter with innovation gating and step recovery.
 *
 * A rejected measurement never changes the estimate. Two mutually-consistent
 * rejected measurements are treated as a real scene change and re-seed the
 * filter, which prevents smoothing across a turn or wall opening. Missing
 * measurements perform prediction only: callers must still report them as
 * invalid (no echo is UNKNOWN, never OPEN).
 *
 * The scalar equations follow Welch & Bishop, section 3:
 * https://www.cs.unc.edu/~welch/media/pdf/kalman_intro.pdf
 * The normalized-innovation gate follows the chi-square measurement-editing
 * method described by NASA:
 * https://ntrs.nasa.gov/api/citations/20250002787/downloads/20250002787.pdf
 */
class RangeKalman {
public:
    enum class Result : uint8_t { INITIALIZED, UPDATED, REJECTED, REINITIALIZED, PREDICTED_ONLY };

    RangeKalman(float processVarianceMm2 = 1.0f,
                float measurementVarianceMm2 = 25.0f,
                float gateNis = 16.0f,
                float stepConsistencyMm = 25.0f,
                uint8_t stepConfirmations = 2)
        : q_(processVarianceMm2), r_(measurementVarianceMm2), gateNis_(gateNis),
          stepConsistencyMm_(stepConsistencyMm), stepConfirmations_(stepConfirmations) {
        clear();
    }

    void configure(float processVarianceMm2, float measurementVarianceMm2,
                   float gateNis, float stepConsistencyMm, uint8_t stepConfirmations) {
        q_ = processVarianceMm2;
        r_ = measurementVarianceMm2;
        gateNis_ = gateNis;
        stepConsistencyMm_ = stepConsistencyMm;
        stepConfirmations_ = stepConfirmations;
        clear();
    }

    void clear() {
        initialized_ = false;
        estimateMm_ = 0.0f;
        varianceMm2_ = r_;
        pendingMm_ = 0.0f;
        pendingCount_ = 0;
    }

    void reset(float measurementMm) {
        initialized_ = true;
        estimateMm_ = measurementMm;
        varianceMm2_ = r_;
        pendingMm_ = 0.0f;
        pendingCount_ = 0;
    }

    Result predictMissing() {
        if (initialized_) varianceMm2_ += q_;
        pendingCount_ = 0;
        return Result::PREDICTED_ONLY;
    }

    Result update(float measurementMm) {
        if (!initialized_) {
            reset(measurementMm);
            return Result::INITIALIZED;
        }

        varianceMm2_ += q_;
        const float innovation = measurementMm - estimateMm_;
        const float innovationVariance = varianceMm2_ + r_;
        const float nis = innovation * innovation / innovationVariance;
        if (nis <= gateNis_) {
            const float gain = varianceMm2_ / innovationVariance;
            estimateMm_ += gain * innovation;
            varianceMm2_ *= (1.0f - gain);
            pendingCount_ = 0;
            return Result::UPDATED;
        }

        if (pendingCount_ > 0 && std::fabs(measurementMm - pendingMm_) <= stepConsistencyMm_) {
            pendingMm_ = measurementMm;
            if (pendingCount_ < 255) ++pendingCount_;
            if (pendingCount_ >= stepConfirmations_) {
                reset(measurementMm);
                return Result::REINITIALIZED;
            }
        } else {
            pendingMm_ = measurementMm;
            pendingCount_ = 1;
        }
        return Result::REJECTED;
    }

    bool initialized() const { return initialized_; }
    float estimateMm() const { return estimateMm_; }
    float varianceMm2() const { return varianceMm2_; }
    float sigmaMm() const { return std::sqrt(varianceMm2_); }

private:
    float q_;
    float r_;
    float gateNis_;
    float stepConsistencyMm_;
    uint8_t stepConfirmations_;
    bool initialized_;
    float estimateMm_;
    float varianceMm2_;
    float pendingMm_;
    uint8_t pendingCount_;
};

} // namespace core
} // namespace echomaze

#endif // ECHOMAZE_CORE_RANGE_KALMAN_H
