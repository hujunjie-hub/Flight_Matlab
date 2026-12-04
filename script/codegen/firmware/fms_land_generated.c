#include "flight_state_machine/fms_internal.h"
#include "Flight_LandDetector.h"

_Static_assert(GROUND_CONTACT_CONTACT == 1 && GROUND_CONTACT_NO_CONTACT == 2 &&
               LANDED_STATE_UNKNOWN == 0 && LANDED_STATE_LANDED == 1 &&
               LANDED_STATE_IN_AIR == 2 && LANDED_STATE_LANDING == 4 &&
               FLIGHT_MODE_AUTO_LAND == 7, "LandDetector enum contract changed");
_Static_assert(LANDED_EVIDENCE_GROUND_CONTACT == 1 && LANDED_EVIDENCE_VERTICAL_STABLE == 2,
               "LandDetector evidence contract changed");

void fms_land_tick(FmsEngine *engine, const FmsInputs *input)
{
    static int initialized;
    if (!initialized) {
        Flight_LandDetector_initialize();
        initialized = 1;
    }
    const uint32_t velocity_bits = NAV_VALID_HORIZONTAL_VELOCITY | NAV_VALID_VERTICAL_VELOCITY;
    const uint32_t required = velocity_bits |
        (engine->config.payload.output_policy_id == 2u ? 0u : NAV_VALID_ACCELERATION);
    uint32_t common = 0;
    uint32_t navigation = 0;
    const float *acceleration = NULL;
    for (unsigned i = 0; i < 3; ++i)
        Flight_LandDetector_U.Velocity[i] = 0.0f;
    if (input->nav_ok) {
        navigation = input->nav->core.valid_mask;
        if (input->cap_ok)
            common = navigation & input->cap->capability_mask;
        for (unsigned i = 0; i < 3; ++i)
            Flight_LandDetector_U.Velocity[i] = input->nav->core.velocity_ned_mps[i];
        acceleration = fms_motion_acceleration(engine, input);
    }
    Flight_LandDetector_U.AccelerationDown = acceleration ? acceleration[2] : 0.0f;
    Flight_LandDetector_U.ObservationFlags[0] = input->ground_contact;
    Flight_LandDetector_U.ObservationFlags[1] = input->nav_ok;
    Flight_LandDetector_U.ObservationFlags[2] = input->cap_ok;
    Flight_LandDetector_U.ObservationFlags[3] = (common & velocity_bits) == velocity_bits;
    Flight_LandDetector_U.ObservationFlags[4] = (navigation & NAV_VALID_VERTICAL_VELOCITY) != 0;
    Flight_LandDetector_U.ObservationFlags[5] = (common & required) == required;
    Flight_LandDetector_U.ObservationFlags[6] = acceleration != NULL;
    Flight_LandDetector_U.ObservationFlags[7] = engine->flight.flight_mode;
    Flight_LandDetector_U.NowUs = input->now_us;

    FmsLand *land = &engine->land;
    Flight_LandDetector_U.PreviousValues[0] = land->state;
    Flight_LandDetector_U.PreviousValues[1] = land->candidate;
    Flight_LandDetector_U.PreviousValues[2] = land->revision;
    Flight_LandDetector_U.PreviousValues[3] = land->evidence_mask;
    Flight_LandDetector_U.PreviousValues[4] = land->stable_ms;
    Flight_LandDetector_U.PreviousTimes[0] = land->since_us;
    Flight_LandDetector_U.PreviousTimes[1] = land->candidate_since_us;
    Flight_LandDetector_U.PreviousConfidence = land->confidence;
    Flight_LandDetector_step();
    land->state = (uint8_t)Flight_LandDetector_Y.NextValues[0];
    land->candidate = (uint8_t)Flight_LandDetector_Y.NextValues[1];
    land->revision = Flight_LandDetector_Y.NextValues[2];
    land->evidence_mask = (uint8_t)Flight_LandDetector_Y.NextValues[3];
    land->stable_ms = Flight_LandDetector_Y.NextValues[4];
    land->since_us = Flight_LandDetector_Y.NextTimes[0];
    land->candidate_since_us = Flight_LandDetector_Y.NextTimes[1];
    land->confidence = Flight_LandDetector_Y.NextConfidence;
}
