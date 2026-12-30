#include "il_point_cloud.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

static int approx(float a, float b, float eps) {
    return fabsf(a - b) <= eps;
}

int main(void) {
    const char *path = "test_roundtrip.pc";

    float v0[12] = {0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f, 0.9f, 1.0f, 1.1f, 1.2f};
    float v1[12] = {2.1f, 2.2f, 2.3f, 2.4f, 2.5f, 2.6f, 2.7f, 2.8f, 2.9f, 3.0f, 3.1f, 3.2f};
    ILWritePoint pts[2] = {
        { {10.0f, 20.0f, 30.0f}, 42u, {0.0f, 0.0f, 1.0f}, v0 },
        { {12.0f, 20.0f, 30.0f}, 99u, {0.0f, 0.0f, 1.0f}, v1 },
    };

    CHECK(il_pc_write_file(path, 12u, pts, 2u));

    /* 1. Test ILPointCloudInStream vtable ABI */
    ILPointCloudInStream *st = il_create_point_cloud_in_stream_cpp(path);
    CHECK(st != NULL);
    CHECK(IL_CALL_0(st, eof) == 0u);
    CHECK(IL_CALL_0(st, get_value_count) == 12);

    float rbuf[12] = {0};
    ILPoint rp = {0};
    rp.value_count = 12u;
    rp.values = rbuf;

    CHECK(IL_CALL_1(st, read_point, &rp) == 1u);
    CHECK(rp.index == 42u);
    CHECK(approx(rp.position[0], 10.0f, 1e-5f));
    CHECK(approx(rp.normal[2], 1.0f, 1e-5f));
    CHECK(approx(rbuf[0], 0.1f, 1e-5f));
    CHECK(approx(rbuf[11], 1.2f, 1e-5f));

    CHECK(IL_CALL_0(st, eof) == 0u);
    CHECK(IL_CALL_1(st, read_point, &rp) == 1u);
    CHECK(rp.index == 99u);
    CHECK(approx(rbuf[0], 2.1f, 1e-5f));

    CHECK(IL_CALL_0(st, eof) == 1u);
    CHECK(IL_CALL_1(st, read_point, &rp) == 0u);
    IL_CALL_1(st, deleting_dtor, 1);

    /* 2. Test C API + ILPointCloud queries */
    ILPointCloud *cloud = ILCreateCloud(path);
    CHECK(cloud != NULL);
    CHECK(ILIsValidCloud(cloud) == 1u);
    CHECK(ILGetPointValueSize(cloud) == 12);

    float qpos[3] = {10.1f, 20.0f, 30.0f};
    float qnrm[3] = {0.0f, 0.0f, 1.0f};
    float qbad[3] = {0.0f, 0.0f, -1.0f};
    float out[12] = {0};

    CHECK(ILGetNearestPointValue(cloud, qpos, qnrm, 1.0f, 0.5f, out) == 1u);
    CHECK(approx(out[0], 0.1f, 1e-5f));
    CHECK(ILGetNearestPointValue(cloud, qpos, qbad, 1.0f, 0.5f, out) == 0u);
    CHECK(ILGetNearestPointValue(cloud, qpos, qbad, 1.0f, 10.0f, out) == 1u);

    float mid[3] = {11.0f, 20.0f, 30.0f};
    CHECK(ILGetFilteredPointValue(cloud, mid, qnrm, 5.0f, 0.5f, 2.0f, out) == 1u);
    /* Midpoint between 10 and 12 with equal weights => average of 0.1 and 2.1 = 1.1 */
    CHECK(approx(out[0], 1.1f, 1e-4f));

    ILDestroyCloud(cloud);

    /* 3. Missing file must return invalid cloud / eof stream gracefully */
    ILPointCloud *missing = ILCreateCloud("nonexistent_file_12345.pc");
    CHECK(missing != NULL);
    CHECK(ILIsValidCloud(missing) == 0u);
    CHECK(ILGetPointValueSize(missing) == 0);
    ILDestroyCloud(missing);

    remove(path);
    printf("All ILPointCloudLib C11 tests PASSED!\n");
    return 0;
}
