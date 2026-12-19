/* Triangle meshes (design note §6.1, §9.2). */
#include "lobj_internal.h"

#include <assert.h>

/* An optional per-corner attribute (UVs or normals): count must be
 * < UINT32_MAX (that value is LOBJ_MESH_NO_INDEX), data and indices are
 * both given exactly when count > 0, and every index is < count or
 * LOBJ_MESH_NO_INDEX. */
static bool attribute_valid(const void *data, size_t count, const uint32_t *indices,
                            size_t index_count)
{
    if (count == 0)
        return data == NULL && indices == NULL;
    if (!data || !indices || count >= UINT32_MAX)
        return false;
    for (size_t i = 0; i < index_count; i++)
        if (indices[i] != LOBJ_MESH_NO_INDEX && indices[i] >= count)
            return false;
    return true;
}

/* *total += count * size; false on overflow. */
static bool add_bytes(size_t *total, size_t count, size_t size)
{
    if (count > (SIZE_MAX - *total) / size)
        return false;
    *total += count * size;
    return true;
}

void lobj_mesh_create_from_desc(lobj_ctx *lobj, const lobj_mesh_desc *desc,
                                lobj_shape *out, lobj_result *err)
{
    assert(lobj != NULL && out != NULL && err != NULL);
    *out = lobj_shape_none();
    if (!desc || !desc->vertices || !desc->indices || desc->vertex_count == 0 ||
        desc->vertex_count > UINT32_MAX || desc->index_count == 0 ||
        desc->index_count % 3 != 0 ||
        !attribute_valid(desc->uvs, desc->uv_count, desc->uv_indices,
                         desc->index_count) ||
        !attribute_valid(desc->normals, desc->normal_count, desc->normal_indices,
                         desc->index_count)) {
        *err = LOBJ_ERR_INVALID_ARG;
        return;
    }
    const size_t nv = desc->vertex_count, ni = desc->index_count;
    const size_t nuv = desc->uv_count, nn = desc->normal_count;
    for (size_t i = 0; i < nv; i++)
        if (!lobj_vec3_is_finite(desc->vertices[i])) {
            *err = LOBJ_ERR_INVALID_ARG;
            return;
        }
    for (size_t i = 0; i < ni; i++)
        if (desc->indices[i] >= nv) {
            *err = LOBJ_ERR_INVALID_ARG;
            return;
        }
    for (size_t i = 0; i < nuv; i++)
        if (!lobj_vec2_is_finite(desc->uvs[i])) {
            *err = LOBJ_ERR_INVALID_ARG;
            return;
        }
    for (size_t i = 0; i < nn; i++)
        if (!lobj_vec3_is_finite(desc->normals[i])) {
            *err = LOBJ_ERR_INVALID_ARG;
            return;
        }

    /* One block: struct, then the real arrays, then the index arrays. */
    size_t bytes = sizeof(lobj_mesh);
    size_t index_arrays = 1 + (nuv > 0) + (nn > 0);
    if (!add_bytes(&bytes, nv, sizeof(lobj_vec3)) ||
        !add_bytes(&bytes, nn, sizeof(lobj_vec3)) ||
        !add_bytes(&bytes, nuv, sizeof(lobj_vec2)) ||
        ni > SIZE_MAX / index_arrays ||
        !add_bytes(&bytes, ni * index_arrays, sizeof(uint32_t))) {
        *err = LOBJ_ERR_OUT_OF_MEMORY;
        return;
    }
    lobj_mesh *m = lobj__alloc(lobj, bytes);
    if (!m) {
        *err = LOBJ_ERR_OUT_OF_MEMORY;
        return;
    }
    m->vertex_count = nv;
    m->triangle_count = ni / 3;
    m->uv_count = nuv;
    m->normal_count = nn;

    lobj_vec3 *v3 = (lobj_vec3 *)(m + 1);
    m->vertices = v3;
    memcpy(m->vertices, desc->vertices, nv * sizeof(lobj_vec3));
    v3 += nv;
    m->normals = nn ? v3 : NULL;
    if (nn)
        memcpy(m->normals, desc->normals, nn * sizeof(lobj_vec3));
    v3 += nn;
    lobj_vec2 *v2 = (lobj_vec2 *)v3;
    m->uvs = nuv ? v2 : NULL;
    if (nuv)
        memcpy(m->uvs, desc->uvs, nuv * sizeof(lobj_vec2));
    v2 += nuv;

    uint32_t *ix = (uint32_t *)v2;
    m->indices = ix;
    memcpy(m->indices, desc->indices, ni * sizeof(uint32_t));
    ix += ni;
    m->uv_indices = nuv ? ix : NULL;
    if (nuv) {
        memcpy(m->uv_indices, desc->uv_indices, ni * sizeof(uint32_t));
        ix += ni;
    }
    m->normal_indices = nn ? ix : NULL;
    if (nn)
        memcpy(m->normal_indices, desc->normal_indices, ni * sizeof(uint32_t));

    m->aabb = lobj_aabb_from_points(m->vertices, nv);
    lobj__object_init(&m->base, lobj);

    out->type = LOBJ_SHAPE_MESH;
    out->mesh = m;
    *err = LOBJ_OK;
}

void lobj_mesh_create(lobj_ctx *lobj, const lobj_vec3 *vertices, size_t vertex_count,
                      const uint32_t *indices, size_t index_count, lobj_shape *out,
                      lobj_result *err)
{
    lobj_mesh_desc d;
    memset(&d, 0, sizeof d);
    d.vertices = vertices;
    d.vertex_count = vertex_count;
    d.indices = indices;
    d.index_count = index_count;
    lobj_mesh_create_from_desc(lobj, &d, out, err);
}

void lobj__mesh_destroy(lobj_mesh *m)
{
    lobj_ctx *lobj = m->base.lobj;
    lobj__object_destroyed(lobj);
    lobj__free(lobj, m);
}

size_t lobj_mesh_vertex_count(const lobj_mesh *m) { return m->vertex_count; }
const lobj_vec3 *lobj_mesh_vertices(const lobj_mesh *m) { return m->vertices; }
size_t lobj_mesh_triangle_count(const lobj_mesh *m) { return m->triangle_count; }
const uint32_t *lobj_mesh_indices(const lobj_mesh *m) { return m->indices; }
size_t lobj_mesh_uv_count(const lobj_mesh *m) { return m->uv_count; }
const lobj_vec2 *lobj_mesh_uvs(const lobj_mesh *m) { return m->uvs; }
const uint32_t *lobj_mesh_uv_indices(const lobj_mesh *m) { return m->uv_indices; }
size_t lobj_mesh_normal_count(const lobj_mesh *m) { return m->normal_count; }
const lobj_vec3 *lobj_mesh_normals(const lobj_mesh *m) { return m->normals; }
const uint32_t *lobj_mesh_normal_indices(const lobj_mesh *m) { return m->normal_indices; }
