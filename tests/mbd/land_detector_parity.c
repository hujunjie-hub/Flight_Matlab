#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "flight_state_machine/fms_internal.h"

void flight_reference_land_tick(FmsEngine *engine, const FmsInputs *input);

static int same_land(const FmsLand *a, const FmsLand *b)
{
    return a->state == b->state && a->candidate == b->candidate &&
        a->revision == b->revision && a->evidence_mask == b->evidence_mask &&
        a->confidence == b->confidence && a->stable_ms == b->stable_ms &&
        a->since_us == b->since_us && a->candidate_since_us == b->candidate_since_us;
}

int main(void)
{
    static FmsEngine expected[2], generated[2];
    static NavigationSnapshot nav;
    static NavigationCapability cap;
    unsigned seen_states = 0;
    unsigned seen_hints = 0;
    const uint32_t valid = NAV_VALID_HORIZONTAL_VELOCITY | NAV_VALID_VERTICAL_VELOCITY |
        NAV_VALID_ACCELERATION;
    const unsigned samples = 2400;
    for (unsigned i = 0; i < samples; ++i) {
        unsigned stream = i % 2u;
        unsigned step = i / 2u;
        unsigned segment = (step / 125u) % 7u;
        uint64_t now = 1000000u + 20000u * step + ((step & 1u) ? 7u : 0u);
        FmsEngine *a = &expected[stream];
        FmsEngine *b = &generated[stream];
        if (step == 0u || step == 870u) {
            a->land = (FmsLand){.revision = step ? UINT32_MAX : 1u};
            b->land = a->land;
        }
        a->config.payload.output_policy_id = stream ? 2u : 1u;
        a->flight.flight_mode = segment == 3u ? FLIGHT_MODE_AUTO_LAND : FLIGHT_MODE_POS_HOLD;
        a->motion.since_us = 800000u;
        a->motion.sample_us = segment == 6u ? 0u : now;
        a->motion.acceleration_ned_mps2[2] = segment == 4u ? 1.0f : 0.0f;
        b->config.payload.output_policy_id = a->config.payload.output_policy_id;
        b->flight.flight_mode = a->flight.flight_mode;
        b->motion = a->motion;

        nav.core.valid_mask = valid;
        cap.capability_mask = segment == 5u ? NAV_VALID_VERTICAL_VELOCITY : valid;
        nav.core.acceleration_ned_mps2[2] = a->motion.acceleration_ned_mps2[2];
        nav.core.velocity_ned_mps[0] = step % 211u == 91u ? NAN : 0.03f;
        nav.core.velocity_ned_mps[2] = segment == 3u ? 0.12f : 0.02f;
        FmsInputs in = {0};
        in.nav = &nav;
        in.cap = &cap;
        in.now_us = now;
        in.nav_ok = (uint8_t)(segment != 6u);
        in.cap_ok = (uint8_t)(step % 131u != 120u);
        in.ground_contact = segment == 2u || segment == 3u ?
            GROUND_CONTACT_NO_CONTACT : GROUND_CONTACT_CONTACT;
        if (step % 251u == 250u)
            in.ground_contact = GROUND_CONTACT_UNKNOWN;
        flight_reference_land_tick(a, &in);
        fms_land_tick(b, &in);
        if (!same_land(&a->land, &b->land)) {
            fprintf(stderr, "M4 LandDetector mismatch at %u: state %u/%u, candidate %u/%u, revision %u/%u\n",
                i, a->land.state, b->land.state, a->land.candidate, b->land.candidate,
                (unsigned)a->land.revision, (unsigned)b->land.revision);
            return 1;
        }
        seen_states |= 1u << a->land.state;
        if (a->land.state == LANDED_STATE_UNKNOWN && a->land.evidence_mask)
            ++seen_hints;
    }
    if (seen_states != 0x17u || !seen_hints) {
        fprintf(stderr, "LandDetector tape missed expected states or advisory contact: 0x%x, %u\n",
                seen_states, seen_hints);
        return 2;
    }
    const uint64_t timestamps[][2] = {
        {50u, UINT64_MAX - 1500u},
        {0u, UINT64_C(1) << 63},
        {UINT64_MAX, 0u},
        {UINT64_C(4294967296000), 0u},
    };
    for (unsigned i = 0; i < sizeof timestamps / sizeof timestamps[0]; ++i) {
        FmsEngine *a = &expected[0];
        FmsEngine *b = &generated[0];
        a->land = (FmsLand){.state = LANDED_STATE_IN_AIR, .candidate = LANDED_STATE_IN_AIR,
                            .since_us = timestamps[i][1], .revision = UINT32_MAX};
        b->land = a->land;
        const FmsInputs in = {.now_us = timestamps[i][0], .ground_contact = GROUND_CONTACT_NO_CONTACT};
        flight_reference_land_tick(a, &in);
        fms_land_tick(b, &in);
        if (!same_land(&a->land, &b->land)) {
            fprintf(stderr, "LandDetector duration mismatch in rollover case %u: %u/%u\n", i,
                    (unsigned)a->land.stable_ms, (unsigned)b->land.stable_ms);
            return 1;
        }
    }
    printf("LAND_HOST_PARITY: %u samples, states 0x%x, %u advisory contact samples, %zu rollover cases\n",
           samples, seen_states, seen_hints, sizeof timestamps / sizeof timestamps[0]);
    return 0;
}
