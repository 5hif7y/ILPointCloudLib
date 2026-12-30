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

    /* 4. Large cloud KD-tree accuracy test (4,096 points vs brute-force oracle) */
    {
        const char *kpath = "test_kdtree_large.pc";
        const uint32_t G = 16u;
        const uint32_t N = G * G * G;
        ILWritePoint *gpts = (ILWritePoint *)malloc((size_t)N * sizeof(ILWritePoint));
        float *gvals = (float *)malloc((size_t)N * 3u * sizeof(float));
        CHECK(gpts != NULL && gvals != NULL);

        uint32_t idx = 0u;
        for (uint32_t z = 0; z < G; ++z) {
            for (uint32_t y = 0; y < G; ++y) {
                for (uint32_t x = 0; x < G; ++x) {
                    float *v = gvals + (size_t)idx * 3u;
                    v[0] = (float)x * 0.1f;
                    v[1] = (float)y * 0.1f;
                    v[2] = (float)z * 0.1f;
                    gpts[idx].position[0] = (float)x * 2.0f;
                    gpts[idx].position[1] = (float)y * 2.0f;
                    gpts[idx].position[2] = (float)z * 2.0f;
                    gpts[idx].index       = idx;
                    gpts[idx].normal[0]   = 0.0f;
                    gpts[idx].normal[1]   = 0.0f;
                    gpts[idx].normal[2]   = (idx & 1u) ? 1.0f : -1.0f;
                    gpts[idx].values      = v;
                    ++idx;
                }
            }
        }
        CHECK(il_pc_write_file(kpath, 3u, gpts, N));

        ILPointCloud *kcloud = ILCreateCloud(kpath);
        CHECK(kcloud != NULL && ILIsValidCloud(kcloud) == 1u);
        CHECK(ILGetPointValueSize(kcloud) == 3);

        /* Verify 32 queries against brute-force nearest and Gaussian-filtered oracle */
        uint32_t rng = 0x12345678u;
        for (int q = 0; q < 32; ++q) {
            rng = rng * 1664525u + 1013904223u;
            float qx = ((float)(rng & 0xFFFFu) / 65535.0f) * 30.0f;
            rng = rng * 1664525u + 1013904223u;
            float qy = ((float)(rng & 0xFFFFu) / 65535.0f) * 30.0f;
            rng = rng * 1664525u + 1013904223u;
            float qz = ((float)(rng & 0xFFFFu) / 65535.0f) * 30.0f;
            float qp[3] = {qx, qy, qz};
            float qn[3] = {0.0f, 0.0f, 1.0f};

            /* Brute-force nearest with normal filter (z == +1) */
            float best_d2 = 1e30f;
            uint32_t best_i = 0u;
            for (uint32_t i = 0; i < N; ++i) {
                if (gpts[i].normal[2] < 0.0f) continue;
                float dx = gpts[i].position[0] - qx;
                float dy = gpts[i].position[1] - qy;
                float dz = gpts[i].position[2] - qz;
                float d2 = dx * dx + dy * dy + dz * dz;
                if (d2 < best_d2) { best_d2 = d2; best_i = i; }
            }

            float kd_out[3] = {0};
            CHECK(ILGetNearestPointValue(kcloud, qp, qn, 100.0f, 0.5f, kd_out) == 1u);
            CHECK(approx(kd_out[0], gpts[best_i].values[0], 1e-5f));
            CHECK(approx(kd_out[1], gpts[best_i].values[1], 1e-5f));
            CHECK(approx(kd_out[2], gpts[best_i].values[2], 1e-5f));

            /* Brute-force filtered with radius 3.5, sigma 1.75 */
            double bf_acc[3] = {0.0, 0.0, 0.0};
            double bf_w = 0.0;
            float r2 = 3.5f * 3.5f;
            float inv_2s2 = 1.0f / (2.0f * 1.75f * 1.75f);
            for (uint32_t i = 0; i < N; ++i) {
                if (gpts[i].normal[2] < 0.0f) continue;
                float dx = gpts[i].position[0] - qx;
                float dy = gpts[i].position[1] - qy;
                float dz = gpts[i].position[2] - qz;
                float d2 = dx * dx + dy * dy + dz * dz;
                if (d2 > r2) continue;
                double w = exp(-(double)d2 * (double)inv_2s2);
                bf_acc[0] += (double)gpts[i].values[0] * w;
                bf_acc[1] += (double)gpts[i].values[1] * w;
                bf_acc[2] += (double)gpts[i].values[2] * w;
                bf_w += w;
            }
            uint8_t got = ILGetFilteredPointValue(kcloud, qp, qn, 3.5f, 0.5f, 1.75f, kd_out);
            CHECK(got == (bf_w > 0.0 ? 1u : 0u));
            if (got) {
                CHECK(approx(kd_out[0], (float)(bf_acc[0] / bf_w), 1e-4f));
                CHECK(approx(kd_out[1], (float)(bf_acc[1] / bf_w), 1e-4f));
                CHECK(approx(kd_out[2], (float)(bf_acc[2] / bf_w), 1e-4f));
            }
        }

        ILDestroyCloud(kcloud);
        free(gpts);
        free(gvals);
        remove(kpath);
    }

    remove(path);
    printf("All ILPointCloudLib C11 tests PASSED!\n");
    return 0;
}
