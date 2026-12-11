#include "flight_state_machine/fms_internal.h"
#include "Flight_OperatorAuthority.h"

_Static_assert(AUTHORITY_NONE == 0 && AUTHORITY_PILOT == 1 && AUTHORITY_MISSION == 2 &&
               FAILSAFE_ACTION_REQUIRED == 2, "Operator authority enum contract changed");
_Static_assert(FLIGHT_MODE_MANUAL_RATE == 1 && FLIGHT_MODE_POS_HOLD == 4 &&
               FLIGHT_MODE_AUTO_MISSION == 5, "Operator switch mode contract changed");
_Static_assert(PRODUCT_MODE_SWITCH_MASK == 15 && PRODUCT_MODE_TAKEOVER_EDGE == 16 &&
               PRODUCT_MODE_SWITCH_MAPPED == 32, "Operator switch bit contract changed");

void fms_authority_update(FmsEngine *engine, const FmsInputs *input)
{
    static bool initialized;
    if (!initialized) {
        Flight_OperatorAuthority_initialize();
        initialized = true;
    }
    const uint32_t bits = input->op_ok ? input->op->payload.mode_switch_bits : 0u;
    const uint8_t mode = (uint8_t)(bits & PRODUCT_MODE_SWITCH_MASK);
    const bool armed = engine->flight.arm_state == ARM_STATE_ARMED;
    bool bench = false;
#ifdef FLIGHT_BENCH_CLOSED_LOOP
    bench = engine->bench_closed_loop != 0u;
#endif
    Flight_OperatorAuthority_U.TimeUs = input->now_us;
    Flight_OperatorAuthority_U.OperatorSwitch = bits;
    Flight_OperatorAuthority_U.OperatorContext[0] = bench;
    Flight_OperatorAuthority_U.OperatorContext[1] = engine->flight.critical_energy_latched;
    Flight_OperatorAuthority_U.OperatorContext[2] = engine->flight.terminal_latched;
    Flight_OperatorAuthority_U.OperatorContext[3] = input->rc_fresh;
    Flight_OperatorAuthority_U.OperatorContext[4] = input->op_ok;
    Flight_OperatorAuthority_U.OperatorContext[5] = (armed || bench) && fms_mode_is_pilot(mode) &&
        fms_capable_for_mode(engine, input, mode, 1u);
    Flight_OperatorAuthority_U.OperatorContext[6] = engine->mission.state == MISSION_STATE_RUNNING;
    Flight_OperatorAuthority_U.OperatorContext[7] = engine->flight.failsafe_level;
    Flight_OperatorAuthority_U.OperatorContext[8] = engine->authority.owner;
    Flight_OperatorAuthority_U.OperatorContext[9] = engine->flight.obstacle_recovery_mode != FLIGHT_MODE_NONE;
    Flight_OperatorAuthority_U.SwitchMemory[0] = engine->authority.last_mode_bits;
    Flight_OperatorAuthority_U.SwitchMemory[1] = engine->authority.latched;
    Flight_OperatorAuthority_U.SwitchMemory[2] = engine->authority.mapped_mode_pending;
    Flight_OperatorAuthority_U.TimeMemory[0] = engine->authority.pilot_since_us;
    Flight_OperatorAuthority_U.TimeMemory[1] = engine->authority.mapped_mode_since_us;
    Flight_OperatorAuthority_U.ArmedFlight = armed;
    Flight_OperatorAuthority_step();

    const uint8_t *actions = Flight_OperatorAuthority_Y.AuthorityActions;
    engine->authority.latched = (uint8_t)Flight_OperatorAuthority_Y.SwitchNext[1];
    engine->authority.pilot_since_us = Flight_OperatorAuthority_Y.TimeNext[0];
    if (actions[0] != UINT8_MAX)
        fms_authority_set(engine, actions[0], actions[1] ? 1u : 0u, 0u);
    if (actions[1]) {
        fms_mission_on_pilot_takeover(engine);
        fms_permit_revoke(engine, 11u);
        (void)fms_mode_transition(engine, actions[2], input, 1u);
    }
    engine->authority.mapped_mode_pending = (uint8_t)Flight_OperatorAuthority_Y.SwitchNext[2];
    engine->authority.mapped_mode_since_us = Flight_OperatorAuthority_Y.TimeNext[1];
    if (actions[3])
        (void)fms_mode_transition(engine, actions[3], input, 1u);
    engine->authority.last_mode_bits = Flight_OperatorAuthority_Y.SwitchNext[0];
}
