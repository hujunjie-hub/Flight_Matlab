#include <stdio.h>
#include "attitude_rate_control/controller_internal.h"

Status flight_reference_grid(const MotionReference *, uint32_t *);
Status flight_reference_locate(const MotionReference *, uint64_t, const MotionReferencePoint **,
                               const MotionReferencePoint **, float *, uint32_t *);
Status flight_reference_sample(const MotionReference *, uint64_t, ProductMotionPoint *);
Status flight_reference_sample_grid(const MotionReference *, uint64_t, uint32_t, ProductMotionPoint *);
void flight_reference_coefficients(const float[3], const float[3], const float[3],
                                   const float[3], const float[3], const float[3], float, float[3][6]);

static void make_knot(MotionReferencePoint *knot, unsigned index, uint32_t step)
{
    knot->offset_us = step * index;
    knot->point.valid_mask = knot->valid_mask = 31u;
    for (unsigned j = 0; j < 3; ++j) {
        knot->point.position_ned_m[j] = (float)(index + j) * 0.03125f;
        knot->point.velocity_ned_mps[j] = (float)(index * (j + 3) % 11) * 0.125f;
        knot->point.acceleration_ned_mps2[j] = (float)(index * (j + 2) % 20) * 0.1f - 1.0f;
    }
    knot->point.yaw_rad = index % 2 ? -3.12f : 3.12f;
    knot->point.yaw_rate_radps = (float)index * 0.015625f;
}

int main(void)
{
    static MotionReference ref;
    const uint64_t sample = UINT64_C(500000000000);
    unsigned coverage = 0;
    for (unsigned i = 0; i < 6000; ++i) {
        uint32_t step = i % 2 ? PRODUCT_ROUTE_PREVIEW_STEP_US : PRODUCT_PREVIEW_STEP_US;
        ref.header.timestamp_sample_us = sample;
        ref.point_count = PRODUCT_PREVIEW_COUNT;
        make_knot(&ref.anchor, 0, step);
        for (unsigned j = 0; j < ref.point_count; ++j)
            make_knot(&ref.points[j], j + 1, step);
        uint64_t offset = (i * 113u) % (step * PRODUCT_PREVIEW_COUNT);
        uint64_t time = sample + offset;
        switch (i % 17) {
        case 0: time = sample - 1; break;
        case 1: time = sample + step * PRODUCT_PREVIEW_COUNT + 1; break;
        case 2: time = sample + step * PRODUCT_PREVIEW_COUNT; break;
        case 3: ref.anchor.offset_us = 1; break;
        case 4: ref.points[12].offset_us++; break;
        case 5: ref.point_count--; break;
        case 6: ref.points[offset / step].point.yaw_rad = NAN; break;
        case 7: ref.points[offset / step].valid_mask = 15; break;
        case 8: time = sample; break;
        case 9: time = sample + (i % PRODUCT_PREVIEW_COUNT) * step; break;
        case 10:
            time = sample + 42;
            ref.anchor.point.yaw_rad = 0;
            ref.points[0].point.yaw_rad = 9.42477796077f;
            break;
        default: break;
        }
        const MotionReferencePoint *aa = NULL, *ab = NULL, *ba = NULL, *bb = NULL;
        uint32_t as = 123, bs = 123;
        Status a = flight_reference_grid(&ref, &as);
        Status b = control_reference_grid(&ref, &bs);
        if (a != b || as != bs) {
            fprintf(stderr, "Reference grid mismatch at %u: %d/%d, %u/%u\n", i, a, b, as, bs);
            return 1;
        }
        float at = -42, bt = -42;
        a = flight_reference_locate(&ref, time, &aa, &ab, &at, &as);
        b = control_reference_locate_segment(&ref, time, &ba, &bb, &bt, &bs);
        if (a != b || aa != ba || ab != bb || at != bt || as != bs) {
            fprintf(stderr, "Reference segment mismatch at %u: %d/%d, %.9g/%.9g\n", i, a, b, at, bt);
            return 1;
        }
        ProductMotionPoint ap, bp;
        memset(&ap, 0xaf, sizeof ap);
        bp = ap;
        if (i % 3 == 0) {
            a = flight_reference_sample_grid(&ref, time, step, &ap);
            b = control_sample_reference_on_grid(&ref, time, step, &bp);
        } else {
            a = flight_reference_sample(&ref, time, &ap);
            b = control_sample_reference(&ref, time, &bp);
        }
        if (a != b || memcmp(&ap, &bp, sizeof ap)) {
            fprintf(stderr, "Reference sample mismatch at %u: %d/%d, yaw %.9g/%.9g\n",
                    i, a, b, ap.yaw_rad, bp.yaw_rad);
            if (a == STATUS_OK && b == STATUS_OK) {
                for (unsigned axis = 0; axis < 3; ++axis)
                    fprintf(stderr, "axis %u: p %a/%a, v %a/%a, a %a/%a\n", axis,
                        ap.position_ned_m[axis], bp.position_ned_m[axis],
                        ap.velocity_ned_mps[axis], bp.velocity_ned_mps[axis],
                        ap.acceleration_ned_mps2[axis], bp.acceleration_ned_mps2[axis]);
                fprintf(stderr, "yaw rate %a/%a\n", ap.yaw_rate_radps, bp.yaw_rate_radps);
            }
            return 1;
        }
        coverage |= a == STATUS_OK ? 1u : a == STATUS_STALE_DATA ? 2u :
                    a == STATUS_NUMERIC_ERROR ? 4u : a == STATUS_INVALID_ARGUMENT ? 8u : 0u;
        if (a == STATUS_OK && aa && ab) {
            float ac[3][6], bc[3][6];
            const ProductMotionPoint *p = &aa->point, *q = &ab->point;
            float h = (float)step * 1e-6f;
            flight_reference_coefficients(p->position_ned_m, p->velocity_ned_mps, p->acceleration_ned_mps2,
                q->position_ned_m, q->velocity_ned_mps, q->acceleration_ned_mps2, h, ac);
            control_reference_hermite_coefficients(p->position_ned_m, p->velocity_ned_mps, p->acceleration_ned_mps2,
                q->position_ned_m, q->velocity_ned_mps, q->acceleration_ned_mps2, h, bc);
            if (memcmp(ac, bc, sizeof ac)) {
                fprintf(stderr, "Hermite coefficient mismatch at %u\n", i);
                return 1;
            }
        }
    }
    if (coverage != 15u)
        return 2;
    printf("REFERENCE_HOST_PARITY: 6000 cases, 20/40 ms grids, byte-exact samples, coverage 0x%x\n", coverage);
    return 0;
}
