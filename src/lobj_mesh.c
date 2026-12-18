/* Triangle meshes (design note §6.1, §9.2). */
#include "lobj_internal.h"

#include <assert.h>

void lobj_mesh_create(lobj_ctx *lobj, const lobj_vec3 *vertices, size_t vertex_count,
                      const uint32_t *indices, size_t index_count, lobj_shape *out,
                      lobj_result *err)
{
    assert(lobj != NULL && out != NULL && err != NULL);
    *out = lobj_shape_none();
    if (!vertices || !indices || vertex_count == 0 || vertex_count > UINT32_MAX ||
        index_count == 0 || index_count % 3 != 0) {
        *err = LOBJ_ERR_INVALID_ARG;
        return;
    }
    for (size_t i = 0; i < vertex_count; i++)
        if (!lobj_vec3_is_finite(vertices[i])) {
            *err = LOBJ_ERR_INVALID_ARG;
            return;
        }
    for (size_t i = 0; i < index_count; i++)
        if (indices[i] >= vertex_count) {
            *err = LOBJ_ERR_INVALID_ARG;
            return;
        }

    /* One block: struct, vertices, indices. */
    size_t vbytes = vertex_count * sizeof(lobj_vec3);
    if (vertex_count > (SIZE_MAX - sizeof(lobj_mesh)) / sizeof(lobj_vec3) ||
        index_count > (SIZE_MAX - sizeof(lobj_mesh) - vbytes) / sizeof(uint32_t)) {
        *err = LOBJ_ERR_OUT_OF_MEMORY;
        return;
    }
    lobj_mesh *m = lobj__alloc(lobj, sizeof(lobj_mesh) + vbytes +
                                         index_count * sizeof(uint32_t));
    if (!m) {
        *err = LOBJ_ERR_OUT_OF_MEMORY;
        return;
    }
    m->vertex_count = vertex_count;
    m->triangle_count = index_count / 3;
    m->vertices = (lobj_vec3 *)(m + 1);
    m->indices = (uint32_t *)(m->vertices + vertex_count);
    memcpy(m->vertices, vertices, vbytes);
    memcpy(m->indices, indices, index_count * sizeof(uint32_t));
    m->aabb = lobj_aabb_from_points(m->vertices, vertex_count);
    lobj__object_init(&m->base, lobj);

    out->type = LOBJ_SHAPE_MESH;
    out->mesh = m;
    *err = LOBJ_OK;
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
