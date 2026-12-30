#ifndef IL_POINT_CLOUD_H
#define IL_POINT_CLOUD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Calling convention for MSVC __thiscall vtable compatibility in pure C11:
 * On x86 Windows, __fastcall with (self, _edx, ...) matches MSVC __thiscall
 * (ECX = this, remaining arguments right-to-left on stack, callee cleans stack).
 * On x64 / non-x86, standard calling convention is used. */
#if defined(_WIN32) && (defined(_M_IX86) || defined(__i386__))
#define IL_THISCALL_0(ret, name, self_t)             ret (__fastcall *name)(self_t *self)
#define IL_THISCALL_1(ret, name, self_t, t1, a1)     ret (__fastcall *name)(self_t *self, void *_edx, t1 a1)
#define IL_THISCALL_0_IMPL(ret, name, self_t)        static ret __fastcall name(self_t *self)
#define IL_THISCALL_1_IMPL(ret, name, self_t, t1, a1) static ret __fastcall name(self_t *self, void *_edx, t1 a1)
#define IL_CALL_0(obj, fn)                           ((obj)->vtbl->fn((obj)))
#define IL_CALL_1(obj, fn, a1)                       ((obj)->vtbl->fn((obj), NULL, (a1)))
#else
#define IL_THISCALL_0(ret, name, self_t)             ret (*name)(self_t *self)
#define IL_THISCALL_1(ret, name, self_t, t1, a1)     ret (*name)(self_t *self, t1 a1)
#define IL_THISCALL_0_IMPL(ret, name, self_t)        static ret name(self_t *self)
#define IL_THISCALL_1_IMPL(ret, name, self_t, t1, a1) static ret name(self_t *self, t1 a1)
#define IL_CALL_0(obj, fn)                           ((obj)->vtbl->fn((obj)))
#define IL_CALL_1(obj, fn, a1)                       ((obj)->vtbl->fn((obj), (a1)))
#endif

#if defined(_WIN32)
#define IL_CDECL __cdecl
#else
#define IL_CDECL
#endif

/* Point sample type constant in binary .pc headers (floatArrayPoint). */
#define IL_PC_VERSION_1        1u
#define IL_PC_POINT_TYPE_FLOAT 7u
#define IL_PC_HEADER_SIZE      176u
#define IL_PC_ATTR_SIZE        40u

/* Caller-filled point record passed to ILPointCloudInStream::readPoint().
 * Layout matches the host's 36-byte x86 struct (40 bytes on x64). */
typedef struct ILPoint {
    float    position[3];
    float    normal[3];
    uint32_t index;
    uint32_t value_count;
    float   *values;
} ILPoint;

/* Minimal header view returned by ILPointCloud::getHeader().
 * Offset +0x1C holds point_type (7 for floatArrayPoint). */
typedef struct ILPointCloudHeaderView {
    uint32_t reserved[7];
    uint32_t point_type;
    uint32_t num_points;
    uint32_t point_size;
    uint32_t value_count;
} ILPointCloudHeaderView;

typedef struct ILPointCloud ILPointCloud;
typedef struct ILPointCloudVtbl {
    IL_THISCALL_1(void, deleting_dtor, ILPointCloud, int, flags);
    IL_THISCALL_0(const ILPointCloudHeaderView *, get_header, ILPointCloud);
} ILPointCloudVtbl;

struct ILPointCloud {
    const ILPointCloudVtbl *vtbl;
};

typedef struct ILPointCloudInStream ILPointCloudInStream;
typedef struct ILPointCloudInStreamVtbl {
    IL_THISCALL_1(void, deleting_dtor, ILPointCloudInStream, int, flags);
    IL_THISCALL_0(uint8_t, eof, ILPointCloudInStream);
    IL_THISCALL_0(int, get_value_count, ILPointCloudInStream);
    IL_THISCALL_1(uint8_t, read_point, ILPointCloudInStream, ILPoint *, out_point);
} ILPointCloudInStreamVtbl;

struct ILPointCloudInStream {
    const ILPointCloudInStreamVtbl *vtbl;
};

/* --- C API (exports 3..8) --- */
ILPointCloud *IL_CDECL ILCreateCloud(const char *filename);
void          IL_CDECL ILDestroyCloud(ILPointCloud *cloud);
uint8_t       IL_CDECL ILIsValidCloud(ILPointCloud *cloud);
int           IL_CDECL ILGetPointValueSize(ILPointCloud *cloud);
uint8_t       IL_CDECL ILGetNearestPointValue(
    ILPointCloud *cloud,
    const float  *position,
    const float  *normal,
    float         max_dist,
    float         max_normal_dev,
    float        *out_values);
uint8_t       IL_CDECL ILGetFilteredPointValue(
    ILPointCloud *cloud,
    const float  *position,
    const float  *normal,
    float         radius,
    float         max_normal_dev,
    float         filter_param,
    float        *out_values);

/* --- C++ ABI factory entry points (exported with MSVC mangled names via .def) --- */
ILPointCloud         *IL_CDECL il_create_point_cloud_cpp(const char *filename);
ILPointCloudInStream *IL_CDECL il_create_point_cloud_in_stream_cpp(const char *filename);

/* --- Standalone C11 writer helper (for tests & tools) --- */
typedef struct ILWritePoint {
    float        position[3];
    uint32_t     index;
    float        normal[3];
    const float *values;
} ILWritePoint;

bool il_pc_write_file(
    const char         *filename,
    uint32_t            value_count,
    const ILWritePoint *points,
    uint32_t            num_points);

#ifdef __cplusplus
}
#endif

#endif /* IL_POINT_CLOUD_H */
