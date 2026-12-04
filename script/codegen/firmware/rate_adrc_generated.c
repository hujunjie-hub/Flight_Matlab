#include "attitude_rate_control/rate_adrc.h"
#include "Flight_RateADRC.h"

/* Compile this file in place of rate_adrc.c, with the generated ERT source.
 * Flight's single Control owner calls the adapter serially. Its three
 * observer histories continue to live in the caller's RateAdrc objects. */
float rate_adrc_torque(RateAdrc *observer, float measured_rate, float inertia,
                      float bandwidth_radps, float correction_limit_nm, float dt,
                      int reset)
{
    static int initialized;
    if (!initialized) {
        Flight_RateADRC_initialize();
        initialized = 1;
    }
    for (unsigned axis = 0; axis < 3; ++axis) {
        Flight_RateADRC_U.MeasuredRate[axis] = measured_rate;
        Flight_RateADRC_U.ObserverRate[axis] = observer->rate;
        Flight_RateADRC_U.DisturbanceNm[axis] = observer->disturbance_nm;
        Flight_RateADRC_U.PreviousAchievedNm[axis] = observer->previous_torque_nm;
        Flight_RateADRC_U.Inertia[axis] = inertia;
        Flight_RateADRC_U.CorrectionLimitNm[axis] = correction_limit_nm;
    }
    Flight_RateADRC_U.BandwidthRadPs = bandwidth_radps;
    Flight_RateADRC_U.ActualDt = dt;
    Flight_RateADRC_U.Reset = reset != 0;
    Flight_RateADRC_step();

    observer->rate = (float)Flight_RateADRC_Y.NextObserverRate[0];
    observer->disturbance_nm = (float)Flight_RateADRC_Y.NextDisturbanceNm[0];
    if (Flight_RateADRC_Y.ResetApplied[0]) {
        observer->previous_torque_nm = 0.0f;
    }
    return (float)Flight_RateADRC_Y.CorrectionTorqueNm[0];
}
