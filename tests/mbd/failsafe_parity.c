#include <stdio.h>
#include <string.h>
#include "flight_state_machine/fms_internal.h"

void flight_reference_failsafe_update(FmsEngine *, const FmsInputs *);
static unsigned trace[12];
static unsigned count;

uint8_t fms_capable_for_mode(const FmsEngine *e, const FmsInputs *in, uint8_t mode, uint8_t entering)
{
    (void)in;
    return (entering ? e->flight.nav_ready_mask : e->flight.nav_candidate_mask) >> mode & 1u;
}

void fms_record_decision(FmsEngine *e, uint16_t code, uint16_t reason, uint32_t request)
{
    (void)request;
    trace[count++] = 0x10000000u | ((unsigned)e->flight.failsafe_level << 20) | ((unsigned)code << 8) | reason;
}

void fms_authority_set(FmsEngine *e, uint8_t owner, uint16_t source, uint16_t reason)
{
    (void)source;
    (void)reason;
    trace[count++] = 0x20000000u | ((unsigned)e->flight.failsafe_level << 20) | owner;
    e->authority.owner = owner;
}

uint8_t fms_mode_transition(FmsEngine *e, uint8_t mode, const FmsInputs *in, uint8_t internal)
{
    (void)in;
    (void)internal;
    trace[count++] = 0x30000000u | ((unsigned)e->flight.failsafe_level << 20) | mode;
    e->flight.flight_mode = mode;
    return 1;
}

void fms_permit_revoke(FmsEngine *e, uint16_t reason)
{
    trace[count++] = 0x40000000u | ((unsigned)e->flight.failsafe_level << 20) | reason;
    e->permit.active = 0;
}

void fms_mission_suspend(FmsEngine *e, uint16_t reason)
{
    trace[count++] = 0x50000000u | ((unsigned)e->flight.failsafe_level << 20) | reason;
    if (e->mission.state == MISSION_STATE_RUNNING)
        e->mission.state = MISSION_STATE_PAUSED;
}

void fms_mission_on_failsafe(FmsEngine *e)
{
    fms_mission_suspend(e, 21u);
}

int main(void)
{
    static FmsEngine a, b;
    static NavigationSnapshot nav;
    static NavigationCapability cap;
    static GuidanceStatus guidance;
    static GuidanceFeasibility feas;
    static ControlCapability ctrl;
    static ActuatorCapability act_cap;
    static ActuatorStatus act;
    static FaultSummary faults;
    uint32_t rng = 171u;
    unsigned seen_levels = 0, seen_fallback_modes = 0, seen_binding = 0;
    const unsigned samples = 16000;
    for (unsigned i = 0; i < samples; ++i) {
        rng = rng * 1664525u + 1013904223u;
        unsigned phase = i % 24u;
        FmsInputs in = {
            .nav=&nav, .cap=&cap, .guidance=&guidance, .feas=&feas, .control=&ctrl,
            .act_status=&act, .act_cap=&act_cap, .faults=&faults,
            .nav_ok=phase != 4, .cap_ok=phase != 5, .control_ok=phase != 6,
            .act_ok=phase != 7, .faults_ok=1, .guidance_ok=1, .feas_ok=1,
            .rc_seen=phase != 10, .rc_fresh=phase != 11,
            .rc_state=phase == 15 ? LINK_STATE_DEGRADED : 0,
            .energy_state=phase == 16 ? ENERGY_LOW : 0,
            .now_us=UINT64_C(4294967296000) + i,
        };
        memset(&a, 0, sizeof a);
        a.flight.arm_state = phase == 1 ? ARM_STATE_DISARMED : ARM_STATE_ARMED;
        a.flight.terminal_latched = phase == 2;
        a.flight.failsafe_level = (uint8_t)((rng >> 12) & 3u);
        a.flight.critical_energy_latched = phase == 12 || phase == 22;
        a.flight.flight_mode = phase == 13 ? FLIGHT_MODE_AUTO_RETURN :
            phase == 14 ? FLIGHT_MODE_AUTO_LAND : FLIGHT_MODE_POS_HOLD;
        a.flight.nav_candidate_mask = (uint32_t)(phase == 18 ? 0u : UINT32_MAX);
        a.flight.nav_ready_mask = (uint32_t)((rng >> 16) & 255u);
        a.flight.arming_start_us = in.now_us - (phase == 19 ? 0u : (rng >> 13) % 260000u);
        a.config.payload.first_reference_timeout_us = phase == 19 ? 900000u : (rng >> 8) % 230000u;
        a.flight.control_link_established = phase == 20;
        a.land.state = phase == 17 ? LANDED_STATE_LANDED : LANDED_STATE_IN_AIR;
        a.authority.owner = phase % 3 == 0 ? AUTHORITY_MISSION : AUTHORITY_PILOT;
        a.mission.state = MISSION_STATE_RUNNING;
        a.flight.directive_epoch = 9;
        a.authority.epoch = 4;
        a.permit.active = phase == 21;
        a.permit.scope = PERMIT_SCOPE_CONTROL_ACTIVE;
        a.permit.binding_since_us = in.now_us - 1;
        a.permit.reference_rebind_until_us = phase % 3 == 0 ? in.now_us + 1 : in.now_us - 1;
        faults.highest_severity = phase == 3 ? 3 : 0;
        nav.core.valid_mask = NAV_VALID_ATTITUDE;
        nav.state_epoch = 31;
        nav.origin_id = 13;
        cap.capability_mask = NAV_VALID_ATTITUDE;
        cap.solution_state = phase == 8 ? 3 : phase == 23 ? 2 : 0;
        ctrl.header.timestamp_publish_us = in.now_us;
        ctrl.health_state = phase == 9 ? 4 : 0;
        ctrl.controllable_dof_mask = phase == 19 || phase == 20 ? 0 : 15u;
        act_cap.available_mask = 15u;
        guidance.guidance_state = phase == 13 || phase == 22 ? GUIDANCE_STATE_REJECTED : 0;
        guidance.authority_epoch = a.authority.epoch;
        guidance.directive_epoch = a.flight.directive_epoch;
        guidance.state_epoch = nav.state_epoch;
        guidance.origin_id = nav.origin_id;
        guidance.reference_epoch = feas.reference_epoch = 8;
        guidance.reference_id = feas.reference_id = 17;
        b = a;
        count = 0;
        flight_reference_failsafe_update(&a, &in);
        const unsigned reference_count = count;
        unsigned reference_trace[12];
        memcpy(reference_trace, trace, count * sizeof(trace[0]));
        count = 0;
        fms_failsafe_update(&b, &in);
        if (count != reference_count || memcmp(reference_trace, trace, count * sizeof(trace[0])) ||
            memcmp(&a.flight, &b.flight, sizeof(a.flight)) || a.authority.owner != b.authority.owner ||
            a.mission.state != b.mission.state || a.permit.active != b.permit.active ||
            a.permit.reference_rebind_until_us != b.permit.reference_rebind_until_us) {
            fprintf(stderr, "Failsafe mismatch at tick %u: level %u/%u, mode %u/%u, effects %u/%u\n",
                i, a.flight.failsafe_level, b.flight.failsafe_level,
                a.flight.flight_mode, b.flight.flight_mode, reference_count, count);
            return 1;
        }
        seen_levels |= 1u << a.flight.failsafe_level;
        if (a.flight.failsafe_level == FAILSAFE_ACTION_REQUIRED &&
            (a.flight.flight_mode != FLIGHT_MODE_POS_HOLD))
            seen_fallback_modes |= 1u << a.flight.flight_mode;
        seen_binding += a.permit.reference_rebind_until_us == 0;
    }
    if (seen_levels != 15u || (seen_fallback_modes & 0xc4u) != 0xc4u || !seen_binding) {
        fprintf(stderr, "Failsafe coverage missed: levels 0x%x, modes 0x%x, binding %u\n",
                seen_levels, seen_fallback_modes, seen_binding);
        return 2;
    }
    printf("FAILSAFE_HOST_PARITY: %u ticks, levels 0x%x, fallback modes 0x%x, %u rebind updates\n",
           samples, seen_levels, seen_fallback_modes, seen_binding);
    return 0;
}
