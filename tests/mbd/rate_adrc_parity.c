#include <math.h>
#include <stdio.h>

#include "rate_adrc.h"

float flight_reference_rate_adrc_torque(RateAdrc *, float, float, float, float, float, int);

static int near_float(float a, float b)
{
    return isfinite(a) && isfinite(b) && fabsf(a-b) <= 1e-5f;
}

int main(void)
{
    RateAdrc generated = {0};
    RateAdrc reference = {0};
    float largest = 0.0f;
    unsigned saturations = 0;
    for (unsigned i = 0; i < 4096; ++i) {
        const float measured = 0.7f * sinf((float)i * 0.009f);
        const float torque = 0.35f * cosf((float)i * 0.003f);
        const float inertia = (i & 1u) ? 0.025f : 0.04f;
        const int reset = i % 173u == 0u;
        const float limit = 0.08f;
        generated.previous_torque_nm = torque;
        reference.previous_torque_nm = torque;

        const float expected = flight_reference_rate_adrc_torque(&reference,
            measured, inertia, 75.0f, limit, 0.001f, reset);
        const float actual = rate_adrc_torque(&generated,
            measured, inertia, 75.0f, limit, 0.001f, reset);
        largest = fmaxf(largest, fabsf(actual-expected));
        if (!near_float(actual, expected) || !near_float(generated.rate, reference.rate) ||
            !near_float(generated.disturbance_nm, reference.disturbance_nm) ||
            !near_float(generated.previous_torque_nm, reference.previous_torque_nm)) {
            fprintf(stderr, "ADRC mismatch at sample %u\n", i);
            return 1;
        }
        if (fabsf(expected) == limit)
            ++saturations;
    }
    if (saturations == 0)
        return 2;
    printf("ADRC_HOST_PARITY: 4096 samples; %u saturations; max correction error %.9g Nm\n",
           saturations, largest);
    return 0;
}
