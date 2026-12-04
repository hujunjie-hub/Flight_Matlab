#include "attitude_rate_control/controller_internal.h"
#include "Flight_ReferenceCurve.h"
#include "Flight_ReferenceGrid.h"

_Static_assert(PRODUCT_PREVIEW_COUNT == 24 && PRODUCT_PREVIEW_STEP_US == 20000 &&
               PRODUCT_ROUTE_PREVIEW_STEP_US == 40000, "MotionReference grid contract changed");
_Static_assert(STATUS_OK == 0 && STATUS_INVALID_ARGUMENT == -1 && STATUS_NUMERIC_ERROR == -5 &&
               STATUS_STALE_DATA == -10, "MotionReference status contract changed");

/* Preserve the M5-06 instrumentation hooks used by the consumer error proof. */
float control_reference_convert_local_time_ex(uint64_t local_us, float scale, double addition)
{
    float base = (float)local_us * scale;
    return addition == 0.0 ? base : (float)((double)base + addition);
}

float control_reference_convert_local_time(uint64_t local_us, float scale)
{
    return control_reference_convert_local_time_ex(local_us, scale, 0.0);
}

uint8_t control_reference_time_within_gamma2(float local_seconds, uint64_t local_us)
{
    const double nu2 = nextafter(2.0 * 0x1p-24, INFINITY);
    const double gamma2 = nextafter(nu2 / (1.0 - nu2), INFINITY);
    const double exact = (double)local_us / 1000000.0;
    return (uint8_t)(fabs((double)local_seconds - exact) <= nextafter(gamma2 * exact, INFINITY));
}

static Status grid_step(const MotionReference *reference, uint64_t time,
                        uint32_t trusted_step, uint8_t operation, ExtY_Flight_ReferenceGrid_T *grid)
{
    if (!reference)
        return STATUS_INVALID_ARGUMENT;
    struct tag_RTM_Flight_ReferenceGrid_T model = {0};
    ExtU_Flight_ReferenceGrid_T in;
    in.GridOffsets[0] = reference->anchor.offset_us;
    for (unsigned i = 0; i < PRODUCT_PREVIEW_COUNT; ++i)
        in.GridOffsets[i + 1] = reference->points[i].offset_us;
    in.PreviewCount = reference->point_count;
    in.ReferenceTimes[0] = reference->header.timestamp_sample_us;
    in.ReferenceTimes[1] = time;
    in.TrustedStepUs = trusted_step;
    in.GridOperation = operation;
    Flight_ReferenceGrid_step(&model, &in, grid);
    return (Status)grid->ResultCode;
}

Status control_reference_grid(const MotionReference *reference, uint32_t *step)
{
    if (!step)
        return STATUS_INVALID_ARGUMENT;
    ExtY_Flight_ReferenceGrid_T grid;
    const Status status = grid_step(reference, 0, 0, 0, &grid);
    if (status == STATUS_OK)
        *step = grid.StepUs;
    return status;
}

static void unpack_knot(float knots[11], const ProductMotionPoint *point)
{
    for (unsigned i = 0; i < 3; ++i) {
        knots[i] = point->position_ned_m[i];
        knots[i + 3] = point->velocity_ned_mps[i];
        knots[i + 6] = point->acceleration_ned_mps2[i];
    }
    knots[9] = point->yaw_rad;
    knots[10] = point->yaw_rate_radps;
}

static Status curve_step(const MotionReferencePoint *a, const MotionReferencePoint *b,
                         const ExtY_Flight_ReferenceGrid_T *grid, uint8_t operation,
                         ExtY_Flight_ReferenceCurve_T *curve)
{
    struct tag_RTM_Flight_ReferenceCurve_T model = {0};
    ExtU_Flight_ReferenceCurve_T in;
    unpack_knot(in.LeftKnotValues, &a->point);
    unpack_knot(in.RightKnotValues, &b->point);
    in.ValidityMasks[0] = a->point.valid_mask;
    in.ValidityMasks[1] = b->point.valid_mask;
    in.ValidityMasks[2] = a->valid_mask;
    in.ValidityMasks[3] = b->valid_mask;
    in.CurveTimes[0] = (float)grid->StepUs * 1e-6f;
    in.CurveTimes[1] = grid->SegmentSeconds;
    in.CurveOperation = operation;
    Flight_ReferenceCurve_step(&model, &in, curve);
    return (Status)curve->ResultCode;
}

static void select_knots(const MotionReference *reference, unsigned index, const MotionReferencePoint **a,
                         const MotionReferencePoint **b)
{
    *a = index ? &reference->points[index - 1] : &reference->anchor;
    *b = &reference->points[index];
}

Status control_reference_locate_segment(const MotionReference *reference, uint64_t time,
                                        const MotionReferencePoint **a,
                                        const MotionReferencePoint **b,
                                        float *seconds, uint32_t *step)
{
    if (!a || !b || !seconds || !step)
        return STATUS_INVALID_ARGUMENT;
    ExtY_Flight_ReferenceGrid_T grid;
    Status status = grid_step(reference, time, 0, 1, &grid);
    if (status != STATUS_OK)
        return status;
    select_knots(reference, grid.LeftKnot, a, b);
    ExtY_Flight_ReferenceCurve_T curve;
    status = curve_step(*a, *b, &grid, 2, &curve);
    if (status == STATUS_OK) {
        *seconds = grid.SegmentSeconds;
        *step = grid.StepUs;
    }
    return status;
}

void control_reference_hermite_coefficients(const float p0[3], const float v0[3], const float a0[3],
                                            const float p1[3], const float v1[3], const float a1[3],
                                            float length, float coefficients[3][6])
{
    struct tag_RTM_Flight_ReferenceCurve_T model = {0};
    ExtU_Flight_ReferenceCurve_T in = {0};
    ExtY_Flight_ReferenceCurve_T curve;
    for (unsigned axis = 0; axis < 3; ++axis) {
        in.LeftKnotValues[axis] = p0[axis];
        in.LeftKnotValues[axis + 3] = v0[axis];
        in.LeftKnotValues[axis + 6] = a0[axis];
        in.RightKnotValues[axis] = p1[axis];
        in.RightKnotValues[axis + 3] = v1[axis];
        in.RightKnotValues[axis + 6] = a1[axis];
    }
    in.CurveTimes[0] = length;
    Flight_ReferenceCurve_step(&model, &in, &curve);
    for (unsigned axis = 0; axis < 3; ++axis)
        for (unsigned term = 0; term < 6; ++term)
            coefficients[axis][term] = curve.HermiteTerms[3 * term + axis];
}

static Status sample(const MotionReference *reference, uint64_t time,
                     uint32_t trusted_step, ProductMotionPoint *out)
{
    if (!out)
        return STATUS_INVALID_ARGUMENT;
    ExtY_Flight_ReferenceGrid_T grid;
    Status status = grid_step(reference, time, trusted_step, 1, &grid);
    if (status != STATUS_OK)
        return status;
    const MotionReferencePoint *a, *b;
    select_knots(reference, grid.LeftKnot, &a, &b);
    ExtY_Flight_ReferenceCurve_T curve;
    status = curve_step(a, b, &grid, 1, &curve);
    if (curve.PointWritten) {
        const float *values = curve.MotionPoint;
        memset(out, 0, sizeof(*out));
        out->valid_mask = 31u;
        for (unsigned axis = 0; axis < 3; ++axis) {
            out->position_ned_m[axis] = values[axis];
            out->velocity_ned_mps[axis] = values[axis + 3];
            out->acceleration_ned_mps2[axis] = values[axis + 6];
        }
        out->yaw_rad = values[9];
        out->yaw_rate_radps = values[10];
    }
    return status;
}

Status control_sample_reference_on_grid(const MotionReference *reference, uint64_t time,
                                        uint32_t step, ProductMotionPoint *out)
{
    if (step != PRODUCT_PREVIEW_STEP_US && step != PRODUCT_ROUTE_PREVIEW_STEP_US)
        return STATUS_INVALID_ARGUMENT;
    return sample(reference, time, step, out);
}

Status control_sample_reference(const MotionReference *reference, uint64_t time,
                                ProductMotionPoint *out)
{
    return sample(reference, time, 0, out);
}
