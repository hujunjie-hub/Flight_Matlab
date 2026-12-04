#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "attitude_rate_control/controller_internal.h"

int flight_reference_inverse4(const float in[4][4], float out[4][4]);
Status control_allocate(const float inv[4][4], const float eff[4][4],
    const float wrench[4], const float lo[4], const float hi[4], ControlAllocation *out);
Status flight_reference_allocate_limited(const float inv[4][4], const float eff[4][4],
    const float wrench[4], const float lo[4], const float hi[4], float minimum,
    float maximum, ControlAllocation *out);
Status flight_reference_allocate_previous(const float inv[4][4], const float eff[4][4],
    const float wrench[4], const float previous[4], const float lo[4], const float hi[4],
    float minimum, float maximum, ControlAllocation *out);

static uint32_t sequence = 31u;

static float between(float low, float high)
{
    sequence = sequence * 1664525u + 1013904223u;
    return low + (high - low) * ((float)(sequence >> 8) / 16777216.0f);
}

static float max_difference(const ControlAllocation *a, const ControlAllocation *b)
{
    if (a->saturated_mask != b->saturated_mask)
        return INFINITY;
    float max_difference = fabsf(a->roll_pitch_scale - b->roll_pitch_scale);
    max_difference = fmaxf(max_difference, fabsf(a->thrust_scale - b->thrust_scale));
    max_difference = fmaxf(max_difference, fabsf(a->yaw_scale - b->yaw_scale));
    for (unsigned i = 0; i < 4; ++i) {
        max_difference = fmaxf(max_difference, fabsf(a->motor[i] - b->motor[i]));
        max_difference = fmaxf(max_difference, fabsf(a->achieved[i] - b->achieved[i]));
        max_difference = fmaxf(max_difference, fabsf(a->residual[i] - b->residual[i]));
    }
    return max_difference;
}

int main(void)
{
    float inv[4][4], reference_inv[4][4];
    const float eff[4][4] = {
        {1, 1, 1, 1}, {0.18f,-0.18f,-0.18f,0.18f},
        {0.18f,0.18f,-0.18f,-0.18f}, {-0.02f,0.02f,-0.02f,0.02f}
    };
    if (!control_inverse4(eff, inv) || !flight_reference_inverse4(eff, reference_inv))
        return 2;
    for (unsigned i = 0; i < 4; ++i)
        for (unsigned j = 0; j < 4; ++j)
            if (inv[i][j] != reference_inv[i][j])
                return 2;
    const float singular[4][4] = {{0}};
    if (control_inverse4(singular, inv) || flight_reference_inverse4(singular, reference_inv))
        return 2;

    unsigned accepted = 0;
    unsigned constrained = 0;
    unsigned rejected = 0;
    unsigned previous_accepted = 0;
    float worst = 0.0f;
    for (unsigned i = 0; i < 5000; ++i) {
        float w[4] = {between(-1.0f, 32.0f), between(-3.0f, 3.0f),
            between(-3.0f, 3.0f), between(-0.6f, 0.6f)};
        float lo[4], hi[4], previous[4], sum_previous = 0.0f;
        for (unsigned j = 0; j < 4; ++j) {
            previous[j] = between(1.0f, 4.0f);
            sum_previous += previous[j];
            lo[j] = i % 3u == 2u ? previous[j] - between(0.001f, 0.5f) : between(0.0f, 2.0f);
            hi[j] = i % 3u == 2u ? previous[j] + between(0.001f, 0.5f) : between(3.0f, 9.0f);
        }
        float minimum = i % 3u == 2u ? sum_previous - 1.0f : between(0.0f, 8.0f);
        float maximum = i % 3u == 2u ? sum_previous + 1.0f : between(8.0f, 28.0f);
        if (i % 29u == 8u)
            lo[0] = hi[0] + 1;
        if (i % 37u == 15u)
            w[2] = NAN;
        ControlAllocation a = {.motor = {-1, -2, -3, -4}, .saturated_mask = UINT32_MAX};
        ControlAllocation b = a;
        Status first, second;
        switch (i % 3u) {
        case 0: {
            float full_minimum = 0.0f, full_maximum = 0.0f;
            for (unsigned j = 0; j < 4; ++j) {
                full_minimum += lo[j];
                full_maximum += hi[j];
            }
            first = flight_reference_allocate_limited(inv, eff, w, lo, hi, full_minimum, full_maximum, &a);
            second = control_allocate(inv, eff, w, lo, hi, &b);
            break;
        }
        case 1:
            first = flight_reference_allocate_limited(inv, eff, w, lo, hi, minimum, maximum, &a);
            second = control_allocate_limited(inv, eff, w, lo, hi, minimum, maximum, &b);
            break;
        default:
            first = flight_reference_allocate_previous(inv, eff, w, previous, lo, hi, minimum, maximum, &a);
            second = control_allocate_from_previous(inv, eff, w, previous, lo, hi, minimum, maximum, &b);
            break;
        }
        if (first != second || max_difference(&a, &b) > 3e-5f) {
            fprintf(stderr, "M6 allocation mismatch %u: status %d/%d, diff %.9g, saturated %u/%u\n",
                i, (int)first, (int)second, max_difference(&a, &b),
                (unsigned)a.saturated_mask, (unsigned)b.saturated_mask);
            return 1;
        }
        if (first == STATUS_OK) {
            ++accepted;
            constrained += a.saturated_mask != 0u;
            previous_accepted += i % 3u == 2u;
            worst = fmaxf(worst, max_difference(&a, &b));
        } else {
            ++rejected;
        }
    }
    if (!accepted || !constrained || !rejected || !previous_accepted)
        return 2;
    printf("X4_HOST_PARITY: 5000 cases, %u feasible, %u saturated, %u previous-origin, %u rejected, max difference %.9g\n",
        accepted, constrained, previous_accepted, rejected, worst);
    return 0;
}
