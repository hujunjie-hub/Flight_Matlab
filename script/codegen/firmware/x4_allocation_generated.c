#include "attitude_rate_control/controller_internal.h"
#include "Flight_X4Allocation.h"
#include "Flight_X4Inverse.h"

_Static_assert(STATUS_OK == 0 && STATUS_INVALID_ARGUMENT == -1 &&
               STATUS_OUT_OF_RANGE == -3 && STATUS_NUMERIC_ERROR == -5,
               "X4 allocation status contract changed");

static void to_column_major(float out[16], const float in[4][4])
{
    for (unsigned column = 0; column < 4; ++column)
        for (unsigned row = 0; row < 4; ++row)
            out[row + 4u * column] = in[row][column];
}

int control_inverse4(const float in[4][4], float out[4][4])
{
    static int initialized;
    if (!initialized) {
        Flight_X4Inverse_initialize();
        initialized = 1;
    }
    to_column_major(Flight_X4Inverse_U.EffectivenessMatrix, in);
    Flight_X4Inverse_step();
    if (!Flight_X4Inverse_Y.Valid)
        return 0;
    for (unsigned column = 0; column < 4; ++column)
        for (unsigned row = 0; row < 4; ++row)
            out[row][column] = Flight_X4Inverse_Y.Inverse[row + 4u * column];
    return 1;
}

static Status allocate(const float inverse[4][4], const float effectiveness[4][4],
                       const float wrench[4], const float lo[4], const float hi[4],
                       float min_thrust, float max_thrust, const float *previous,
                       uint8_t policy, ControlAllocation *out)
{
    static int initialized;
    if (!out)
        return STATUS_INVALID_ARGUMENT;
    if (!initialized) {
        Flight_X4Allocation_initialize();
        initialized = 1;
    }
    to_column_major(Flight_X4Allocation_U.InverseMix, inverse);
    to_column_major(Flight_X4Allocation_U.Effectiveness, effectiveness);
    for (unsigned i = 0; i < 4; ++i) {
        Flight_X4Allocation_U.Wrench[i] = wrench[i];
        Flight_X4Allocation_U.MotorMinimum[i] = lo[i];
        Flight_X4Allocation_U.MotorMaximum[i] = hi[i];
        Flight_X4Allocation_U.PreviousMotor[i] = previous ? previous[i] : 0.0f;
    }
    Flight_X4Allocation_U.CollectiveRange[0] = min_thrust;
    Flight_X4Allocation_U.CollectiveRange[1] = max_thrust;
    Flight_X4Allocation_U.OriginPolicy = policy;
    Flight_X4Allocation_step();

    if (Flight_X4Allocation_Y.Written) {
        const float *values = Flight_X4Allocation_Y.Allocation;
        for (unsigned i = 0; i < 4; ++i) {
            out->motor[i] = values[i];
            out->achieved[i] = values[4 + i];
            out->residual[i] = values[8 + i];
        }
        out->roll_pitch_scale = values[12];
        out->thrust_scale = values[13];
        out->yaw_scale = values[14];
        out->saturated_mask = Flight_X4Allocation_Y.SaturatedMask;
    }
    return (Status)Flight_X4Allocation_Y.Status;
}

Status control_allocate_limited(const float inv[4][4], const float eff[4][4],
                                const float wrench[4], const float lo[4],
                                const float hi[4], float min_thrust,
                                float max_thrust, ControlAllocation *out)
{
    return allocate(inv, eff, wrench, lo, hi, min_thrust, max_thrust, NULL, 0u, out);
}

Status control_allocate_from_previous(const float inv[4][4], const float eff[4][4],
                                      const float wrench[4], const float previous[4],
                                      const float lo[4], const float hi[4], float min_thrust,
                                      float max_thrust, ControlAllocation *out)
{
    return allocate(inv, eff, wrench, lo, hi, min_thrust, max_thrust, previous, 2u, out);
}

Status control_allocate(const float inv[4][4], const float eff[4][4],
                        const float wrench[4], const float lo[4], const float hi[4],
                        ControlAllocation *out)
{
    float min_thrust = 0.0f;
    float max_thrust = 0.0f;
    for (unsigned i = 0; i < 4; ++i) {
        min_thrust += lo[i];
        max_thrust += hi[i];
    }
    return control_allocate_limited(inv, eff, wrench, lo, hi, min_thrust, max_thrust, out);
}
