#include <stdio.h>
#include <string.h>
#include "flight_state_machine/fms_internal.h"

void flight_reference_authority_update(FmsEngine *, const FmsInputs *);

static unsigned trace[12];
static unsigned size;

uint8_t fms_mode_is_pilot(uint8_t mode)
{
    return mode >= FLIGHT_MODE_MANUAL_RATE && mode <= FLIGHT_MODE_POS_HOLD;
}

uint8_t fms_capable_for_mode(const FmsEngine *e, const FmsInputs *in, uint8_t mode, uint8_t entering)
{
    return in->cap_ok && (!entering || (e->flight.nav_ready_mask & (1u << mode)));
}

void fms_authority_set(FmsEngine *e, uint8_t owner, uint16_t source, uint16_t reason)
{
    trace[size++] = 0x100u | ((unsigned)owner << 4) | source;
    (void)reason;
    if (e->authority.owner != owner || e->authority.source_id != source) {
        e->authority.owner = owner;
        e->authority.source_id = source;
        ++e->authority.epoch;
        ++e->flight.directive_epoch;
    }
}

void fms_mission_on_pilot_takeover(FmsEngine *e)
{
    trace[size++] = 0x200u;
    if (e->mission.state == MISSION_STATE_RUNNING)
        e->mission.state = MISSION_STATE_PAUSED;
}

void fms_permit_revoke(FmsEngine *e, uint16_t reason)
{
    trace[size++] = 0x300u | reason;
    e->permit.active = 0;
}

uint8_t fms_mode_transition(FmsEngine *e, uint8_t mode, const FmsInputs *in, uint8_t internal)
{
    trace[size++] = 0x400u | mode;
    if (!internal || !fms_capable_for_mode(e, in, mode, 1))
        return 0;
    if (e->flight.flight_mode != mode) {
        e->flight.flight_mode = mode;
        e->flight.mode_since_us = in->now_us;
        ++e->flight.directive_epoch;
    }
    return 1;
}

int main(void)
{
    static FmsEngine expected, generated;
    static OperatorInput op;
    unsigned coverage = 0;
    const unsigned phases = 30;
    for (unsigned i = 0; i < 12000; ++i) {
        unsigned k = i % phases;
        uint8_t armed = i % 120 < 90;
        uint32_t bits = PRODUCT_MODE_SWITCH_MAPPED | FLIGHT_MODE_MANUAL_ATTITUDE;
        if (k < 2) bits |= PRODUCT_MODE_TAKEOVER_EDGE;
        if (k >= 4 && k <= 13) bits = PRODUCT_MODE_SWITCH_MAPPED | FLIGHT_MODE_ALT_HOLD;
        if (k >= 16 && k <= 18) bits = FLIGHT_MODE_AUTO_MISSION;
        if (k == 20 || k == 24)
            bits = PRODUCT_MODE_SWITCH_MAPPED | PRODUCT_MODE_TAKEOVER_EDGE | FLIGHT_MODE_MANUAL_RATE;
        if (k == 23)
            bits = PRODUCT_MODE_SWITCH_MAPPED | PRODUCT_MODE_TAKEOVER_EDGE | FLIGHT_MODE_POS_HOLD;
        op.payload.mode_switch_bits = bits;
        const FmsInputs in = {
            .now_us = UINT64_C(4290000000) + UINT64_C(20000) * i,
            .op = &op, .op_ok = k != 26, .rc_fresh = k != 22 && k != 28,
            .cap_ok = k != 24 && (i % 13u || k != 0),
        };
        expected.flight.arm_state = generated.flight.arm_state = armed ? ARM_STATE_ARMED : ARM_STATE_DISARMED;
        expected.flight.failsafe_level = generated.flight.failsafe_level = (i % 53 == 52) ? 2u : 0u;
        expected.flight.critical_energy_latched = generated.flight.critical_energy_latched = (i % 89 == 0);
        expected.flight.terminal_latched = generated.flight.terminal_latched = (i % 97 == 7);
        expected.flight.nav_ready_mask = generated.flight.nav_ready_mask = (i % 3 ? 30u : 28u);
        expected.flight.obstacle_recovery_mode = generated.flight.obstacle_recovery_mode =
            k == 23 ? FLIGHT_MODE_ALT_HOLD : FLIGHT_MODE_NONE;
        if (k == 16 && i % 60 == 16)
            expected.mission.state = generated.mission.state = MISSION_STATE_RUNNING;
#ifdef FLIGHT_BENCH_CLOSED_LOOP
        expected.bench_closed_loop = generated.bench_closed_loop = i % 240 >= 120;
#endif
        uint8_t old_pending = expected.authority.mapped_mode_pending;
        uint8_t old_owner = expected.authority.owner;
        size = 0;
        flight_reference_authority_update(&expected, &in);
        unsigned count = size;
        unsigned reference_trace[12];
        memcpy(reference_trace, trace, count * sizeof(trace[0]));
        size = 0;
        fms_authority_update(&generated, &in);
        if (count != size || memcmp(reference_trace, trace, count * sizeof(trace[0])) ||
            memcmp(&expected.authority, &generated.authority, sizeof(expected.authority)) ||
            memcmp(&expected.flight, &generated.flight, sizeof(expected.flight)) ||
            expected.mission.state != generated.mission.state) {
            fprintf(stderr, "Authority mismatch at tick %u: owner %u/%u, mode %u/%u, actions %u/%u\n",
                    i, expected.authority.owner, generated.authority.owner,
                    expected.flight.flight_mode, generated.flight.flight_mode, count, size);
            return 1;
        }
        if (old_owner != AUTHORITY_PILOT && expected.authority.owner == AUTHORITY_PILOT)
            coverage |= 1u;
        if (expected.authority.owner == AUTHORITY_MISSION)
            coverage |= 2u;
        if (old_pending == FLIGHT_MODE_ALT_HOLD && expected.flight.flight_mode == FLIGHT_MODE_ALT_HOLD)
            coverage |= 4u;
        if (!in.rc_fresh && old_owner == AUTHORITY_PILOT && expected.authority.owner == AUTHORITY_NONE)
            coverage |= 8u;
        if (armed && k == 23 && !expected.flight.critical_energy_latched &&
            !expected.flight.terminal_latched && expected.authority.owner == old_owner)
            coverage |= 16u;
    }
    if (coverage != 31u) {
        fprintf(stderr, "Authority test missed an expected case: 0x%x\n", coverage);
        return 2;
    }
    printf("AUTHORITY_HOST_PARITY: 12000 ticks, coverage 0x%x\n", coverage);
    return 0;
}
