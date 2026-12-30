#include "il_point_cloud.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(_MSC_VER) && defined(IL_PC_BUILD_DLL)
#if defined(_M_IX86)
#pragma comment(linker, "/ALTERNATENAME:?ILCreatePointCloud@@YAPAVILPointCloud@@PBD@Z=_il_create_point_cloud_cpp")
#pragma comment(linker, "/ALTERNATENAME:?ILCreatePointCloudInStream@@YAPAVILPointCloudInStream@@PBD@Z=_il_create_point_cloud_in_stream_cpp")
#pragma comment(linker, "/EXPORT:?ILCreatePointCloud@@YAPAVILPointCloud@@PBD@Z,@1")
#pragma comment(linker, "/EXPORT:?ILCreatePointCloudInStream@@YAPAVILPointCloudInStream@@PBD@Z,@2")
#pragma comment(linker, "/EXPORT:ILCreateCloud=_ILCreateCloud,@3")
#pragma comment(linker, "/EXPORT:ILDestroyCloud=_ILDestroyCloud,@4")
#pragma comment(linker, "/EXPORT:ILGetFilteredPointValue=_ILGetFilteredPointValue,@5")
#pragma comment(linker, "/EXPORT:ILGetNearestPointValue=_ILGetNearestPointValue,@6")
#pragma comment(linker, "/EXPORT:ILGetPointValueSize=_ILGetPointValueSize,@7")
#pragma comment(linker, "/EXPORT:ILIsValidCloud=_ILIsValidCloud,@8")
#elif defined(_M_X64)
#pragma comment(linker, "/EXPORT:?ILCreatePointCloud@@YAPEAVILPointCloud@@PEBD@Z=il_create_point_cloud_cpp,@1")
#pragma comment(linker, "/EXPORT:?ILCreatePointCloudInStream@@YAPEAVILPointCloudInStream@@PEBD@Z=il_create_point_cloud_in_stream_cpp,@2")
#pragma comment(linker, "/EXPORT:ILCreateCloud=ILCreateCloud,@3")
#pragma comment(linker, "/EXPORT:ILDestroyCloud=ILDestroyCloud,@4")
#pragma comment(linker, "/EXPORT:ILGetFilteredPointValue=ILGetFilteredPointValue,@5")
#pragma comment(linker, "/EXPORT:ILGetNearestPointValue=ILGetNearestPointValue,@6")
#pragma comment(linker, "/EXPORT:ILGetPointValueSize=ILGetPointValueSize,@7")
#pragma comment(linker, "/EXPORT:ILIsValidCloud=ILIsValidCloud,@8")
#endif
#endif

/* --- Little-endian binary helpers --- */

static uint32_t read_u32_le(const uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static float read_f32_le(const uint8_t *p) {
    uint32_t u = read_u32_le(p);
    float f = 0.0f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

static void write_u32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void write_f32_le(uint8_t *p, float f) {
    uint32_t u = 0u;
    memcpy(&u, &f, sizeof(u));
    write_u32_le(p, u);
}

/* --- Parsed header metadata --- */

typedef struct ParsedHeader {
    uint32_t version;
    uint32_t point_type;
    uint32_t num_points;
    uint32_t point_size;
    uint32_t attr_count;
    uint32_t value_count;
    long     data_offset;
} ParsedHeader;

static bool parse_pc_header(FILE *fp, ParsedHeader *out) {
    uint8_t hdr[IL_PC_HEADER_SIZE];
    if (fread(hdr, 1, IL_PC_HEADER_SIZE, fp) != IL_PC_HEADER_SIZE) {
        return false;
    }

    uint32_t version = read_u32_le(hdr + 0);
    if (version != IL_PC_VERSION_1) {
        return false;
    }

    /* Signature at offsets 4..67 must begin with "IL Point Cloud\0". */
    if (memcmp(hdr + 4, "IL Point Cloud", 15) != 0) {
        return false;
    }

    uint32_t point_type = read_u32_le(hdr + 68);
    if (point_type != IL_PC_POINT_TYPE_FLOAT) {
        return false;
    }

    uint32_t num_points = read_u32_le(hdr + 164);
    uint32_t point_size = read_u32_le(hdr + 168);
    uint32_t attr_count = read_u32_le(hdr + 172);
    if (attr_count == 0u || attr_count > 64u || point_size < 32u) {
        return false;
    }

    uint32_t value_count = 0u;
    for (uint32_t i = 0; i < attr_count; ++i) {
        uint8_t attr[IL_PC_ATTR_SIZE];
        if (fread(attr, 1, IL_PC_ATTR_SIZE, fp) != IL_PC_ATTR_SIZE) {
            return false;
        }
        uint32_t cnt = read_u32_le(attr + 36);
        if (i == 0u) {
            value_count = cnt;
        }
    }

    if (value_count > (UINT32_MAX - 32u) / 4u) {
        return false;
    }
    if (point_size != 32u + 4u * value_count) {
        return false;
    }

    out->version     = version;
    out->point_type  = point_type;
    out->num_points  = num_points;
    out->point_size  = point_size;
    out->attr_count  = attr_count;
    out->value_count = value_count;
    out->data_offset = (long)(IL_PC_HEADER_SIZE + attr_count * IL_PC_ATTR_SIZE);
    return true;
}

/* ============================================================================
 * ILPointCloudInStream implementation
 * ============================================================================ */

typedef struct StreamImpl {
    ILPointCloudInStream base;
    FILE                *fp;
    ParsedHeader         hdr;
    uint32_t             points_read;
    uint8_t             *rec_buf;
    bool                 valid;
} StreamImpl;

static void stream_close(StreamImpl *s) {
    if (s->fp) {
        fclose(s->fp);
        s->fp = NULL;
    }
    free(s->rec_buf);
    s->rec_buf = NULL;
    s->valid = false;
}

IL_THISCALL_1_IMPL(void, stream_deleting_dtor, ILPointCloudInStream, int, flags) {
#if defined(_WIN32) && (defined(_M_IX86) || defined(__i386__))
    (void)_edx;
#endif
    StreamImpl *s = (StreamImpl *)self;
    if (!s) return;
    stream_close(s);
    if (flags & 1) {
        free(s);
    }
}

IL_THISCALL_0_IMPL(uint8_t, stream_eof, ILPointCloudInStream) {
    const StreamImpl *s = (const StreamImpl *)self;
    if (!s || !s->valid || !s->fp) return 1u;
    return (s->points_read >= s->hdr.num_points) ? 1u : 0u;
}

IL_THISCALL_0_IMPL(int, stream_get_value_count, ILPointCloudInStream) {
    const StreamImpl *s = (const StreamImpl *)self;
    if (!s || !s->valid) return 0;
    return (int)s->hdr.value_count;
}

IL_THISCALL_1_IMPL(uint8_t, stream_read_point, ILPointCloudInStream, ILPoint *, out_point) {
#if defined(_WIN32) && (defined(_M_IX86) || defined(__i386__))
    (void)_edx;
#endif
    StreamImpl *s = (StreamImpl *)self;
    if (!s || !s->valid || !s->fp || !out_point || s->points_read >= s->hdr.num_points) {
        return 0u;
    }

    if (fread(s->rec_buf, 1, s->hdr.point_size, s->fp) != s->hdr.point_size) {
        s->valid = false;
        return 0u;
    }

    out_point->position[0] = read_f32_le(s->rec_buf + 0);
    out_point->position[1] = read_f32_le(s->rec_buf + 4);
    out_point->position[2] = read_f32_le(s->rec_buf + 8);
    out_point->index       = read_u32_le(s->rec_buf + 12);
    out_point->normal[0]   = read_f32_le(s->rec_buf + 16);
    out_point->normal[1]   = read_f32_le(s->rec_buf + 20);
    out_point->normal[2]   = read_f32_le(s->rec_buf + 24);
    uint32_t rec_vals      = read_u32_le(s->rec_buf + 28);

    uint32_t copy_n = s->hdr.value_count;
    if (rec_vals < copy_n) copy_n = rec_vals;
    if (out_point->values && out_point->value_count > 0u) {
        if (out_point->value_count < copy_n) copy_n = out_point->value_count;
        for (uint32_t i = 0; i < copy_n; ++i) {
            out_point->values[i] = read_f32_le(s->rec_buf + 32u + i * 4u);
        }
    }

    s->points_read += 1u;
    return 1u;
}

static const ILPointCloudInStreamVtbl g_stream_vtbl = {
    stream_deleting_dtor,
    stream_eof,
    stream_get_value_count,
    stream_read_point
};

ILPointCloudInStream *IL_CDECL il_create_point_cloud_in_stream_cpp(const char *filename) {
    if (!filename) return NULL;

    StreamImpl *s = (StreamImpl *)calloc(1, sizeof(StreamImpl));
    if (!s) return NULL;
    s->base.vtbl = &g_stream_vtbl;

    s->fp = fopen(filename, "rb");
    if (!s->fp) {
        return &s->base; /* Matches original DLL: returns object with eof() == true */
    }

    if (!parse_pc_header(s->fp, &s->hdr)) {
        fclose(s->fp);
        s->fp = NULL;
        return &s->base;
    }

    s->rec_buf = (uint8_t *)malloc(s->hdr.point_size);
    if (!s->rec_buf) {
        fclose(s->fp);
        s->fp = NULL;
        return &s->base;
    }

    s->valid = true;
    return &s->base;
}

/* ============================================================================
 * ILPointCloud (in-memory cloud + spatial queries)
 * ============================================================================ */

typedef struct StoredPoint {
    float    pos[3];
    float    nrm[3];
    uint32_t index;
} StoredPoint;

typedef struct KDNode {
    uint32_t point_idx;
    int32_t  left;
    int32_t  right;
    uint8_t  axis;
    float    split;
} KDNode;

typedef struct CloudImpl {
    ILPointCloud           base;
    ILPointCloudHeaderView header_view;
    ParsedHeader           hdr;
    StoredPoint           *points;
    float                 *values; /* num_points * value_count */
    KDNode                *kd_nodes;
    uint32_t               kd_count;
    int32_t                kd_root;
    bool                   valid;
} CloudImpl;

static void cloud_free_data(CloudImpl *c) {
    free(c->points);
    free(c->values);
    free(c->kd_nodes);
    c->points = NULL;
    c->values = NULL;
    c->kd_nodes = NULL;
    c->kd_count = 0u;
    c->kd_root = -1;
    c->valid = false;
    c->header_view.point_type = 0u;
}

/* --- Balanced 3D KD-Tree construction & queries --- */

static void kd_swap_u32(uint32_t *a, uint32_t *b) {
    uint32_t t = *a;
    *a = *b;
    *b = t;
}

/* Iterative quickselect (nth_element) partitioning order[lo..hi) around target index mid. */
static void kd_nth_element(
    const StoredPoint *pts,
    uint32_t          *order,
    uint32_t           lo,
    uint32_t           mid,
    uint32_t           hi,
    uint8_t            axis)
{
    while (hi - lo > 1u) {
        uint32_t m = lo + ((hi - lo) >> 1);
        uint32_t last = hi - 1u;
        /* Median-of-three pivot selection */
        float va = pts[order[lo]].pos[axis];
        float vb = pts[order[m]].pos[axis];
        float vc = pts[order[last]].pos[axis];
        uint32_t pivot_pos = m;
        if (va < vb) {
            if (vb < vc) pivot_pos = m;
            else if (va < vc) pivot_pos = last;
            else pivot_pos = lo;
        } else {
            if (va < vc) pivot_pos = lo;
            else if (vb < vc) pivot_pos = last;
            else pivot_pos = m;
        }
        float pivot_val = pts[order[pivot_pos]].pos[axis];
        kd_swap_u32(&order[pivot_pos], &order[last]);

        /* Three-way partition (< pivot, == pivot, > pivot) handles duplicate coordinates cleanly. */
        uint32_t lt = lo;
        uint32_t i  = lo;
        uint32_t gt = last;
        while (i <= gt) {
            float v = pts[order[i]].pos[axis];
            if (v < pivot_val) {
                kd_swap_u32(&order[lt], &order[i]);
                ++lt;
                ++i;
            } else if (v > pivot_val) {
                kd_swap_u32(&order[i], &order[gt]);
                if (gt == 0u) break;
                --gt;
            } else {
                ++i;
            }
        }

        if (mid < lt) {
            hi = lt;
        } else if (mid > gt) {
            lo = gt + 1u;
        } else {
            return;
        }
    }
}

static int32_t kd_build_rec(
    CloudImpl *c,
    uint32_t  *order,
    uint32_t   lo,
    uint32_t   hi)
{
    if (lo >= hi) return -1;

    /* Choose split axis with largest bounding-box extent. */
    float bmin[3], bmax[3];
    const float *p0 = c->points[order[lo]].pos;
    for (int a = 0; a < 3; ++a) {
        bmin[a] = p0[a];
        bmax[a] = p0[a];
    }
    for (uint32_t i = lo + 1u; i < hi; ++i) {
        const float *p = c->points[order[i]].pos;
        for (int a = 0; a < 3; ++a) {
            if (p[a] < bmin[a]) bmin[a] = p[a];
            if (p[a] > bmax[a]) bmax[a] = p[a];
        }
    }
    uint8_t axis = 0u;
    float ext0 = bmax[0] - bmin[0];
    float ext1 = bmax[1] - bmin[1];
    float ext2 = bmax[2] - bmin[2];
    if (ext1 > ext0 && ext1 >= ext2) axis = 1u;
    else if (ext2 > ext0 && ext2 > ext1) axis = 2u;

    uint32_t mid = lo + ((hi - lo) >> 1);
    kd_nth_element(c->points, order, lo, mid, hi, axis);

    int32_t node_id = (int32_t)(c->kd_count++);
    uint32_t pt_idx = order[mid];
    c->kd_nodes[node_id].point_idx = pt_idx;
    c->kd_nodes[node_id].axis      = axis;
    c->kd_nodes[node_id].split     = c->points[pt_idx].pos[axis];
    c->kd_nodes[node_id].left      = kd_build_rec(c, order, lo, mid);
    c->kd_nodes[node_id].right     = kd_build_rec(c, order, mid + 1u, hi);
    return node_id;
}

static void cloud_build_kdtree(CloudImpl *c) {
    c->kd_nodes = NULL;
    c->kd_count = 0u;
    c->kd_root  = -1;
    uint32_t n = c->hdr.num_points;
    if (n == 0u) return;

    c->kd_nodes = (KDNode *)malloc((size_t)n * sizeof(KDNode));
    uint32_t *order = (uint32_t *)malloc((size_t)n * sizeof(uint32_t));
    if (!c->kd_nodes || !order) {
        free(c->kd_nodes);
        free(order);
        c->kd_nodes = NULL;
        return;
    }
    for (uint32_t i = 0u; i < n; ++i) order[i] = i;
    c->kd_root = kd_build_rec(c, order, 0u, n);
    free(order);
}

IL_THISCALL_1_IMPL(void, cloud_deleting_dtor, ILPointCloud, int, flags) {
#if defined(_WIN32) && (defined(_M_IX86) || defined(__i386__))
    (void)_edx;
#endif
    CloudImpl *c = (CloudImpl *)self;
    if (!c) return;
    cloud_free_data(c);
    if (flags & 1) {
        free(c);
    }
}

IL_THISCALL_0_IMPL(const ILPointCloudHeaderView *, cloud_get_header, ILPointCloud) {
    const CloudImpl *c = (const CloudImpl *)self;
    return c ? &c->header_view : NULL;
}

static const ILPointCloudVtbl g_cloud_vtbl = {
    cloud_deleting_dtor,
    cloud_get_header
};

static bool normal_within_threshold(const float a[3], const float b[3], float max_dev) {
    if (max_dev <= 0.0f) return true;
    float la = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    float lb = sqrtf(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
    if (la < 1e-6f || lb < 1e-6f) return true;
    float dot = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (la * lb);
    if (dot > 1.0f) dot = 1.0f;
    if (dot < -1.0f) dot = -1.0f;
    /* Accept either angle-in-radians threshold (acos(dot) <= max_dev) or cosine threshold.
     * For max_dev >= pi, all directions pass (matches probe behavior with max_dev = 10.0). */
    if (max_dev >= 3.14159265f) return true;
    return acosf(dot) <= max_dev;
}

ILPointCloud *IL_CDECL il_create_point_cloud_cpp(const char *filename) {
    if (!filename) return NULL;

    CloudImpl *c = (CloudImpl *)calloc(1, sizeof(CloudImpl));
    if (!c) return NULL;
    c->base.vtbl = &g_cloud_vtbl;

    FILE *fp = fopen(filename, "rb");
    if (!fp) return &c->base;

    if (!parse_pc_header(fp, &c->hdr)) {
        fclose(fp);
        return &c->base;
    }

    uint32_t n  = c->hdr.num_points;
    uint32_t vc = c->hdr.value_count;
    if (n > 0u) {
        c->points = (StoredPoint *)malloc((size_t)n * sizeof(StoredPoint));
        c->values = (float *)malloc((size_t)n * (size_t)vc * sizeof(float));
        uint8_t *rec = (uint8_t *)malloc(c->hdr.point_size);
        if (!c->points || !c->values || !rec) {
            free(rec);
            fclose(fp);
            cloud_free_data(c);
            return &c->base;
        }

        for (uint32_t i = 0; i < n; ++i) {
            if (fread(rec, 1, c->hdr.point_size, fp) != c->hdr.point_size) {
                free(rec);
                fclose(fp);
                cloud_free_data(c);
                return &c->base;
            }
            StoredPoint *sp = &c->points[i];
            sp->pos[0] = read_f32_le(rec + 0);
            sp->pos[1] = read_f32_le(rec + 4);
            sp->pos[2] = read_f32_le(rec + 8);
            sp->index  = read_u32_le(rec + 12);
            sp->nrm[0] = read_f32_le(rec + 16);
            sp->nrm[1] = read_f32_le(rec + 20);
            sp->nrm[2] = read_f32_le(rec + 24);

            float *dst = c->values + (size_t)i * (size_t)vc;
            for (uint32_t k = 0; k < vc; ++k) {
                dst[k] = read_f32_le(rec + 32u + k * 4u);
            }
        }
        free(rec);
    }

    fclose(fp);
    cloud_build_kdtree(c);
    c->header_view.point_type  = c->hdr.point_type;
    c->header_view.num_points  = c->hdr.num_points;
    c->header_view.point_size  = c->hdr.point_size;
    c->header_view.value_count = c->hdr.value_count;
    c->valid = true;
    return &c->base;
}

/* --- C API exports --- */

ILPointCloud *IL_CDECL ILCreateCloud(const char *filename) {
    return il_create_point_cloud_cpp(filename);
}

void IL_CDECL ILDestroyCloud(ILPointCloud *cloud) {
    if (!cloud) return;
    IL_CALL_1(cloud, deleting_dtor, 1);
}

uint8_t IL_CDECL ILIsValidCloud(ILPointCloud *cloud) {
    if (!cloud) return 0u;
    const ILPointCloudHeaderView *hv = IL_CALL_0(cloud, get_header);
    return (hv && hv->point_type == IL_PC_POINT_TYPE_FLOAT) ? 1u : 0u;
}

int IL_CDECL ILGetPointValueSize(ILPointCloud *cloud) {
    if (!ILIsValidCloud(cloud)) return 0;
    const CloudImpl *c = (const CloudImpl *)cloud;
    return (int)c->hdr.value_count;
}

typedef struct NearestQuery {
    const CloudImpl *cloud;
    const float     *pos;
    const float     *nrm;
    float            max_normal_dev;
    float            best_d2;
    uint32_t         best_idx;
    bool             found;
} NearestQuery;

static void kd_nearest_rec(NearestQuery *q, int32_t node_id) {
    if (node_id < 0) return;
    const KDNode *node = &q->cloud->kd_nodes[node_id];
    const StoredPoint *p = &q->cloud->points[node->point_idx];

    float dx = p->pos[0] - q->pos[0];
    float dy = p->pos[1] - q->pos[1];
    float dz = p->pos[2] - q->pos[2];
    float d2 = dx * dx + dy * dy + dz * dz;
    if (d2 <= q->best_d2) {
        if (!q->nrm || normal_within_threshold(p->nrm, q->nrm, q->max_normal_dev)) {
            if (!q->found || d2 < q->best_d2 || (d2 == q->best_d2 && node->point_idx < q->best_idx)) {
                q->best_d2  = d2;
                q->best_idx = node->point_idx;
                q->found    = true;
            }
        }
    }

    float diff = q->pos[node->axis] - node->split;
    int32_t first  = (diff <= 0.0f) ? node->left  : node->right;
    int32_t second = (diff <= 0.0f) ? node->right : node->left;

    kd_nearest_rec(q, first);
    if (diff * diff <= q->best_d2) {
        kd_nearest_rec(q, second);
    }
}

uint8_t IL_CDECL ILGetNearestPointValue(
    ILPointCloud *cloud,
    const float  *position,
    const float  *normal,
    float         max_dist,
    float         max_normal_dev,
    float        *out_values)
{
    if (!ILIsValidCloud(cloud) || !position || !out_values) return 0u;
    const CloudImpl *c = (const CloudImpl *)cloud;
    if (c->hdr.num_points == 0u || c->hdr.value_count == 0u) return 0u;

    float max_d2 = (max_dist > 0.0f) ? (max_dist * max_dist) : 1e30f;

    if (c->kd_nodes && c->kd_root >= 0) {
        NearestQuery q;
        q.cloud          = c;
        q.pos            = position;
        q.nrm            = normal;
        q.max_normal_dev = max_normal_dev;
        q.best_d2        = max_d2;
        q.best_idx       = 0u;
        q.found          = false;
        kd_nearest_rec(&q, c->kd_root);
        if (!q.found) return 0u;
        memcpy(out_values,
               c->values + (size_t)q.best_idx * (size_t)c->hdr.value_count,
               (size_t)c->hdr.value_count * sizeof(float));
        return 1u;
    }

    /* Fallback linear scan if KD-tree allocation failed. */
    float best_d2 = max_d2;
    bool  found = false;
    uint32_t best_idx = 0u;

    for (uint32_t i = 0; i < c->hdr.num_points; ++i) {
        const StoredPoint *p = &c->points[i];
        float dx = p->pos[0] - position[0];
        float dy = p->pos[1] - position[1];
        float dz = p->pos[2] - position[2];
        float d2 = dx * dx + dy * dy + dz * dz;
        if (d2 > best_d2) continue;
        if (normal && !normal_within_threshold(p->nrm, normal, max_normal_dev)) continue;
        best_d2  = d2;
        best_idx = i;
        found    = true;
    }

    if (!found) return 0u;
    memcpy(out_values,
           c->values + (size_t)best_idx * (size_t)c->hdr.value_count,
           (size_t)c->hdr.value_count * sizeof(float));
    return 1u;
}

typedef struct FilteredQuery {
    const CloudImpl *cloud;
    const float     *pos;
    const float     *nrm;
    float            r2;
    float            max_normal_dev;
    float            inv_2s2;
    uint32_t         vc;
    double          *accum;
    double           w_sum;
} FilteredQuery;

static void kd_filtered_rec(FilteredQuery *q, int32_t node_id) {
    if (node_id < 0) return;
    const KDNode *node = &q->cloud->kd_nodes[node_id];
    const StoredPoint *p = &q->cloud->points[node->point_idx];

    float dx = p->pos[0] - q->pos[0];
    float dy = p->pos[1] - q->pos[1];
    float dz = p->pos[2] - q->pos[2];
    float d2 = dx * dx + dy * dy + dz * dz;
    if (d2 <= q->r2) {
        if (!q->nrm || normal_within_threshold(p->nrm, q->nrm, q->max_normal_dev)) {
            double w = (q->inv_2s2 > 0.0f) ? exp(-(double)d2 * (double)q->inv_2s2) : 1.0;
            if (w < 1e-12) w = 1e-12;
            const float *src = q->cloud->values + (size_t)node->point_idx * (size_t)q->vc;
            for (uint32_t k = 0; k < q->vc; ++k) {
                q->accum[k] += (double)src[k] * w;
            }
            q->w_sum += w;
        }
    }

    float diff = q->pos[node->axis] - node->split;
    if (diff <= 0.0f) {
        kd_filtered_rec(q, node->left);
        if (diff * diff <= q->r2) kd_filtered_rec(q, node->right);
    } else {
        kd_filtered_rec(q, node->right);
        if (diff * diff <= q->r2) kd_filtered_rec(q, node->left);
    }
}

uint8_t IL_CDECL ILGetFilteredPointValue(
    ILPointCloud *cloud,
    const float  *position,
    const float  *normal,
    float         radius,
    float         max_normal_dev,
    float         filter_param,
    float        *out_values)
{
    if (!ILIsValidCloud(cloud) || !position || !out_values) return 0u;
    const CloudImpl *c = (const CloudImpl *)cloud;
    uint32_t vc = c->hdr.value_count;
    if (c->hdr.num_points == 0u || vc == 0u) return 0u;

    float r = (radius > 0.0f) ? radius : 1e15f;
    float r2 = r * r;
    float sigma = (filter_param > 0.0f) ? filter_param : (r * 0.5f);
    float inv_2s2 = (sigma > 1e-6f) ? (1.0f / (2.0f * sigma * sigma)) : 0.0f;

    double stack_accum[64];
    double *accum = (vc <= 64u) ? stack_accum : (double *)malloc((size_t)vc * sizeof(double));
    if (!accum) return 0u;
    for (uint32_t k = 0; k < vc; ++k) accum[k] = 0.0;

    double w_sum = 0.0;
    if (c->kd_nodes && c->kd_root >= 0) {
        FilteredQuery q;
        q.cloud          = c;
        q.pos            = position;
        q.nrm            = normal;
        q.r2             = r2;
        q.max_normal_dev = max_normal_dev;
        q.inv_2s2        = inv_2s2;
        q.vc             = vc;
        q.accum          = accum;
        q.w_sum          = 0.0;
        kd_filtered_rec(&q, c->kd_root);
        w_sum = q.w_sum;
    } else {
        for (uint32_t i = 0; i < c->hdr.num_points; ++i) {
            const StoredPoint *p = &c->points[i];
            float dx = p->pos[0] - position[0];
            float dy = p->pos[1] - position[1];
            float dz = p->pos[2] - position[2];
            float d2 = dx * dx + dy * dy + dz * dz;
            if (d2 > r2) continue;
            if (normal && !normal_within_threshold(p->nrm, normal, max_normal_dev)) continue;

            double w = (inv_2s2 > 0.0f) ? exp(-(double)d2 * (double)inv_2s2) : 1.0;
            if (w < 1e-12) w = 1e-12;
            const float *src = c->values + (size_t)i * (size_t)vc;
            for (uint32_t k = 0; k < vc; ++k) {
                accum[k] += (double)src[k] * w;
            }
            w_sum += w;
        }
    }

    if (w_sum <= 0.0) {
        if (accum != stack_accum) free(accum);
        return 0u;
    }
    double inv_w = 1.0 / w_sum;
    for (uint32_t k = 0; k < vc; ++k) {
        out_values[k] = (float)(accum[k] * inv_w);
    }
    if (accum != stack_accum) free(accum);
    return 1u;
}

/* ============================================================================
 * Standalone C11 binary .pc writer
 * ============================================================================ */

bool il_pc_write_file(
    const char         *filename,
    uint32_t            value_count,
    const ILWritePoint *points,
    uint32_t            num_points)
{
    if (!filename || (num_points > 0u && !points)) return false;
    if (value_count > (UINT32_MAX - 32u) / 4u) return false;

    FILE *fp = fopen(filename, "wb");
    if (!fp) return false;

    uint32_t point_size = 32u + 4u * value_count;
    uint8_t hdr[IL_PC_HEADER_SIZE];
    memset(hdr, 0, sizeof(hdr));
    write_u32_le(hdr + 0, IL_PC_VERSION_1);
    memcpy(hdr + 4, "IL Point Cloud", 14);
    write_u32_le(hdr + 68, IL_PC_POINT_TYPE_FLOAT);
    write_u32_le(hdr + 164, num_points);
    write_u32_le(hdr + 168, point_size);
    write_u32_le(hdr + 172, 1u);

    uint8_t attr[IL_PC_ATTR_SIZE];
    memset(attr, 0, sizeof(attr));
    memcpy(attr + 0, "values", 6);
    write_u32_le(attr + 36, value_count);

    bool ok = (fwrite(hdr, 1, sizeof(hdr), fp) == sizeof(hdr))
           && (fwrite(attr, 1, sizeof(attr), fp) == sizeof(attr));

    uint8_t *rec = ok ? (uint8_t *)malloc(point_size) : NULL;
    if (ok && !rec) ok = false;

    for (uint32_t i = 0; ok && i < num_points; ++i) {
        const ILWritePoint *pt = &points[i];
        write_f32_le(rec + 0,  pt->position[0]);
        write_f32_le(rec + 4,  pt->position[1]);
        write_f32_le(rec + 8,  pt->position[2]);
        write_u32_le(rec + 12, pt->index);
        write_f32_le(rec + 16, pt->normal[0]);
        write_f32_le(rec + 20, pt->normal[1]);
        write_f32_le(rec + 24, pt->normal[2]);
        write_u32_le(rec + 28, value_count);
        for (uint32_t k = 0; k < value_count; ++k) {
            write_f32_le(rec + 32u + k * 4u, pt->values ? pt->values[k] : 0.0f);
        }
        if (fwrite(rec, 1, point_size, fp) != point_size) {
            ok = false;
        }
    }

    free(rec);
    if (fclose(fp) != 0) ok = false;
    return ok;
}
