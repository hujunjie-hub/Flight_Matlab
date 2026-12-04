#include "flight_state_machine/fms_internal.h"
#include "Flight_FailsafeDecision.h"

_Static_assert(FAILSAFE_NORMAL == 0 && FAILSAFE_DEGRADED == 1 && FAILSAFE_ACTION_REQUIRED == 2 &&
               FAILSAFE_TERMINAL == 3 && FLIGHT_MODE_AUTO_RETURN == 6 && FLIGHT_MODE_AUTO_LAND == 7 &&
               FLIGHT_MODE_MANUAL_ATTITUDE == 2 && FMS_ARM_REFERENCE_WINDOW_US == 100000,
               "Failsafe model contract changed");

static bool guidance_rejected(const FmsEngine *e, const FmsInputs *in)
{
    return in->guidance_ok && in->feas_ok && in->nav_ok &&
        in->guidance->guidance_state == GUIDANCE_STATE_REJECTED && !in->feas->feasible &&
        in->guidance->authority_epoch == e->authority.epoch &&
        in->guidance->directive_epoch == e->flight.directive_epoch &&
        in->guidance->state_epoch == in->nav->state_epoch &&
        in->guidance->origin_id == in->nav->origin_id &&
        in->guidance->reference_epoch == in->feas->reference_epoch &&
        in->guidance->reference_id == in->feas->reference_id;
}

void fms_failsafe_update(FmsEngine *e, const FmsInputs *in)
{
    static bool initialized;
    if (!initialized) {
        Flight_FailsafeDecision_initialize();
        initialized = true;
    }
    const bool armed = e->flight.arm_state == ARM_STATE_ARMED;
    const bool inspect_inputs = armed && !e->flight.terminal_latched;
    const bool rejected = inspect_inputs && guidance_rejected(e, in);
    const uint8_t mode = e->flight.flight_mode;
    uint8_t *f = Flight_FailsafeDecision_U.FlightConditions;
    f[0] = e->flight.terminal_latched;
    f[1] = armed;
    f[2] = e->land.state == LANDED_STATE_LANDED;
    f[3] = inspect_inputs && (!in->nav_ok || !in->cap_ok || in->cap->solution_state == 3u ||
        !(in->cap->capability_mask & in->nav->core.valid_mask & NAV_VALID_ATTITUDE));
    f[4] = inspect_inputs && in->control_ok && e->permit.active && e->permit.scope == PERMIT_SCOPE_CONTROL_ACTIVE &&
        in->control->header.timestamp_publish_us > e->permit.binding_since_us;
    f[5] = inspect_inputs && in->faults_ok && in->faults->highest_severity >= 3u;
    f[6] = inspect_inputs && (!in->act_ok || in->act_status->fault_mask ||
        (in->act_cap->available_mask & 15u) != 15u);
    f[7] = inspect_inputs && in->control_ok && in->control->health_state >= 4u;
    f[8] = in->control_ok;
    f[9] = inspect_inputs && in->control_ok && (in->control->controllable_dof_mask & 15u) == 15u;
    f[10] = e->flight.control_link_established;
    f[11] = in->rc_seen;
    f[12] = in->rc_fresh;
    f[13] = e->flight.critical_energy_latched;
    f[14] = inspect_inputs && fms_capable_for_mode(e, in, mode, 0u);
    f[15] = rejected && mode == FLIGHT_MODE_AUTO_RETURN;
    f[16] = rejected && e->mission.state == MISSION_STATE_RUNNING;
    f[17] = inspect_inputs && (in->rc_state == LINK_STATE_DEGRADED || in->energy_state == ENERGY_LOW ||
        !in->cap_ok || in->cap->solution_state == 2u);
    f[18] = e->authority.owner == AUTHORITY_PILOT;
    f[19] = mode == FLIGHT_MODE_AUTO_LAND || mode == FLIGHT_MODE_EMERGENCY_LAND;
    f[20] = inspect_inputs && fms_capable_for_mode(e, in, FLIGHT_MODE_AUTO_RETURN, 1u);
    f[21] = inspect_inputs && fms_capable_for_mode(e, in, FLIGHT_MODE_AUTO_LAND, 1u);
    f[22] = inspect_inputs && fms_capable_for_mode(e, in, FLIGHT_MODE_MANUAL_ATTITUDE, 1u);
    Flight_FailsafeDecision_U.FlightTimes[0] = in->now_us;
    Flight_FailsafeDecision_U.FlightTimes[1] = e->flight.arming_start_us;
    Flight_FailsafeDecision_U.FlightTimes[2] = e->config.payload.first_reference_timeout_us;
    Flight_FailsafeDecision_U.FlightTimes[3] = e->permit.reference_rebind_until_us;
    Flight_FailsafeDecision_U.PreviousLevel = e->flight.failsafe_level;
    Flight_FailsafeDecision_step();

    const uint8_t *actions = Flight_FailsafeDecision_Y.SafetyEffects;
    if (actions[1])
        e->permit.reference_rebind_until_us = 0;
    if (actions[2])
        fms_record_decision(e, DECISION_FORCE_SAFE_ACTION, 0u, 0u);
    e->flight.failsafe_level = actions[0] == FAILSAFE_TERMINAL && actions[9]
        ? FAILSAFE_ACTION_REQUIRED : actions[0];
    if (actions[3])
        fms_authority_set(e, AUTHORITY_NONE, 0u, 0u);
    if (actions[4])
        (void)fms_mode_transition(e, actions[4], in, 1u);
    e->flight.failsafe_level = actions[0];
    if (actions[5])
        e->flight.terminal_latched = 1u;
    if (actions[6])
        fms_mission_suspend(e, 18u);
    if (actions[7])
        fms_permit_revoke(e, 18u);
    if (actions[8])
        fms_record_decision(e, DECISION_FORCE_SAFE_ACTION, 18u, 0u);
    if (actions[9])
        fms_mission_on_failsafe(e);
}
