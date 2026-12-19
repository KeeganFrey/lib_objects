/* Triangle meshes (design note §6.1, §9.2). */
#include "lobj_internal.h"

#include <assert.h>

/* An optional per-corner or per-triangle attribute (UVs, normals, material
 * slots): count must be < UINT32_MAX (that value is LOBJ_MESH_NO_INDEX),
 * data and indices are both given exactly when count > 0, and every index
 * is < count or LOBJ_MESH_NO_INDEX. */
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
                         desc->index_count) ||
        !attribute_valid(desc->material_names, desc->material_count,
                         desc->material_indices, desc->index_count / 3)) {
        *err = LOBJ_ERR_INVALID_ARG;
        return;
    }
    const size_t nv = desc->vertex_count, ni = desc->index_count, nt = ni / 3;
    const size_t nuv = desc->uv_count, nn = desc->normal_count;
    const size_t nm = desc->material_count;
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
    size_t name_bytes = 0;
    for (size_t i = 0; i < nm; i++) {
        if (!desc->material_names[i]) {
            *err = LOBJ_ERR_INVALID_ARG;
            return;
        }
        size_t len = strlen(desc->material_names[i]) + 1;
        if (len > SIZE_MAX - name_bytes) {
            *err = LOBJ_ERR_OUT_OF_MEMORY;
            return;
        }
        name_bytes += len;
    }

    /* One block: the struct, then each array aligned for its type, then the
     * material name strings. */
    size_t bytes = sizeof(lobj_mesh);
    size_t o_v = 0, o_n = 0, o_uv = 0, o_i = 0, o_uvi = 0, o_ni = 0;
    size_t o_names = 0, o_mi = 0, o_str = 0;
    if (!lobj__layout(&bytes, &o_v, nv, sizeof(lobj_vec3), _Alignof(lobj_vec3)) ||
        !lobj__layout(&bytes, &o_n, nn, sizeof(lobj_vec3), _Alignof(lobj_vec3)) ||
        !lobj__layout(&bytes, &o_uv, nuv, sizeof(lobj_vec2), _Alignof(lobj_vec2)) ||
        !lobj__layout(&bytes, &o_names, nm, sizeof(char *), _Alignof(char *)) ||
        !lobj__layout(&bytes, &o_i, ni, sizeof(uint32_t), _Alignof(uint32_t)) ||
        !lobj__layout(&bytes, &o_uvi, nuv ? ni : 0, sizeof(uint32_t),
                      _Alignof(uint32_t)) ||
        !lobj__layout(&bytes, &o_ni, nn ? ni : 0, sizeof(uint32_t),
                      _Alignof(uint32_t)) ||
        !lobj__layout(&bytes, &o_mi, nm ? nt : 0, sizeof(uint32_t),
                      _Alignof(uint32_t)) ||
        !lobj__layout(&bytes, &o_str, name_bytes, 1, 1)) {
        *err = LOBJ_ERR_OUT_OF_MEMORY;
        return;
    }
    lobj_mesh *m = lobj__alloc(lobj, bytes);
    if (!m) {
        *err = LOBJ_ERR_OUT_OF_MEMORY;
        return;
    }
    char *base = (char *)m;
    m->vertex_count = nv;
    m->triangle_count = nt;
    m->uv_count = nuv;
    m->normal_count = nn;
    m->material_count = nm;

    m->vertices = (lobj_vec3 *)(base + o_v);
    memcpy(m->vertices, desc->vertices, nv * sizeof(lobj_vec3));
    m->indices = (uint32_t *)(base + o_i);
    memcpy(m->indices, desc->indices, ni * sizeof(uint32_t));

    m->uvs = NULL;
    m->uv_indices = NULL;
    if (nuv) {
        m->uvs = (lobj_vec2 *)(base + o_uv);
        memcpy(m->uvs, desc->uvs, nuv * sizeof(lobj_vec2));
        m->uv_indices = (uint32_t *)(base + o_uvi);
        memcpy(m->uv_indices, desc->uv_indices, ni * sizeof(uint32_t));
    }
    m->normals = NULL;
    m->normal_indices = NULL;
    if (nn) {
        m->normals = (lobj_vec3 *)(base + o_n);
        memcpy(m->normals, desc->normals, nn * sizeof(lobj_vec3));
        m->normal_indices = (uint32_t *)(base + o_ni);
        memcpy(m->normal_indices, desc->normal_indices, ni * sizeof(uint32_t));
    }
    m->material_names = NULL;
    m->material_indices = NULL;
    if (nm) {
        m->material_names = (const char **)(base + o_names);
        char *str = base + o_str;
        for (size_t i = 0; i < nm; i++) {
            size_t len = strlen(desc->material_names[i]) + 1;
            memcpy(str, desc->material_names[i], len);
            m->material_names[i] = str;
            str += len;
        }
        m->material_indices = (uint32_t *)(base + o_mi);
        memcpy(m->material_indices, desc->material_indices, nt * sizeof(uint32_t));
    }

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
size_t lobj_mesh_material_count(const lobj_mesh *m) { return m->material_count; }
const uint32_t *lobj_mesh_material_indices(const lobj_mesh *m) { return m->material_indices; }

const char *lobj_mesh_material_name(const lobj_mesh *m, size_t i)
{
    assert(i < m->material_count);
    return m->material_names[i];
}
