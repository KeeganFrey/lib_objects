/* Wavefront OBJ loading (design note §6.1, phase 3; materials §7.1). */
#include "lobj_internal.h"

#include "lib_objects/lobj_mtl.h"
#include "lib_objects/lobj_obj.h"

#include <assert.h>

/* One face corner: 0-based position, UV and normal indices. A missing UV
 * or normal is LOBJ_MESH_NO_INDEX. */
typedef struct {
    uint32_t v, t, n;
} obj_corner;

typedef struct {
    lobj_ctx   *lobj;
    lobj_vec3  *verts;
    size_t      nverts, cap_verts;
    lobj_vec2  *uvs;
    size_t      nuvs, cap_uvs;
    lobj_vec3  *normals;
    size_t      nnormals, cap_normals;
    /* Per triangle corner; all three hold nidx entries. */
    uint32_t   *idx, *uv_idx, *n_idx;
    size_t      nidx, cap_idx, cap_uv_idx, cap_n_idx;
    obj_corner *poly; /* corners of the current face */
    size_t      cap_poly;
    /* Material slots from usemtl: names as offsets into slot_pool. */
    char       *slot_pool;
    size_t      slot_pool_len, cap_slot_pool;
    size_t     *slots;
    size_t      nslots, cap_slots;
    uint32_t    cur_slot;        /* LOBJ_MESH_NO_INDEX before any usemtl */
    uint32_t   *tri_slot;        /* one per triangle (nidx / 3) */
    size_t      cap_tri_slot;
    /* mtllib file names, each NUL-terminated, back to back. */
    char       *libs;
    size_t      libs_len, cap_libs, nlibs;
} obj_parser;

static bool is_digit(char c) { return c >= '0' && c <= '9'; }

/* One index field of a vertex reference, s to e: an optional '-' and at
 * least one digit, not 0. Resolves it to a 0-based index into an array that
 * currently holds `count` elements. Positive indices may refer to elements
 * defined later; they are checked once the whole file has been read. */
static bool parse_ref(const char *s, const char *e, size_t count, uint32_t *out)
{
    bool neg = false;
    if (s < e && *s == '-') {
        neg = true;
        s++;
    }
    if (s == e)
        return false;
    uint64_t v = 0;
    for (; s < e; s++) {
        if (!is_digit(*s))
            return false;
        v = v * 10 + (uint64_t)(*s - '0');
        if (v > UINT32_MAX)
            return false;
    }
    if (v == 0)
        return false;
    if (neg) {
        if (v > count)
            return false;
        *out = (uint32_t)(count - v);
    } else {
        *out = (uint32_t)(v - 1);
    }
    return true;
}

/* Vertex reference "i", "i/t", "i//n" or "i/t/n". t may be empty only when
 * n follows ("i//n"). A missing t or n gives LOBJ_MESH_NO_INDEX. */
static bool parse_corner(const obj_parser *ps, const char *s, size_t len,
                         obj_corner *out)
{
    const char *end = s + len, *e = s;
    while (e < end && *e != '/')
        e++;
    out->t = LOBJ_MESH_NO_INDEX;
    out->n = LOBJ_MESH_NO_INDEX;
    if (e < end) {
        const char *t = e + 1, *te = t;
        while (te < end && *te != '/')
            te++;
        if (te == end) { /* i/t */
            if (!parse_ref(t, te, ps->nuvs, &out->t))
                return false;
        } else {         /* i/t/n or i//n */
            const char *n = te + 1, *ne = n;
            while (ne < end && *ne != '/')
                ne++;
            if (ne != end || (t != te && !parse_ref(t, te, ps->nuvs, &out->t)) ||
                !parse_ref(n, ne, ps->nnormals, &out->n))
                return false;
        }
    }
    return parse_ref(s, e, ps->nverts, &out->v);
}

static lobj_result parse_vertex(obj_parser *ps, const char *p, const char *end)
{
    real c[3];
    lobj_result r = lobj__parse_reals(&p, end, c, 3, 3);
    if (r != LOBJ_OK)
        return r;
    /* Further components (w, vertex colors) are ignored. */
    if (ps->nverts >= UINT32_MAX)
        return LOBJ_ERR_PARSE;
    if (!lobj__reserve(ps->lobj, (void **)&ps->verts, &ps->cap_verts, ps->nverts + 1,
                       sizeof *ps->verts))
        return LOBJ_ERR_OUT_OF_MEMORY;
    ps->verts[ps->nverts++] = lobj_vec3_make(c[0], c[1], c[2]);
    return LOBJ_OK;
}

/* "vt u [v [w]]": v defaults to 0 and w is ignored. */
static lobj_result parse_uv(obj_parser *ps, const char *p, const char *end)
{
    real c[2];
    lobj_result r = lobj__parse_reals(&p, end, c, 2, 1);
    if (r != LOBJ_OK)
        return r;
    if (ps->nuvs >= UINT32_MAX - 1) /* UINT32_MAX is LOBJ_MESH_NO_INDEX */
        return LOBJ_ERR_PARSE;
    if (!lobj__reserve(ps->lobj, (void **)&ps->uvs, &ps->cap_uvs, ps->nuvs + 1,
                       sizeof *ps->uvs))
        return LOBJ_ERR_OUT_OF_MEMORY;
    ps->uvs[ps->nuvs++] = lobj_vec2_make(c[0], c[1]);
    return LOBJ_OK;
}

/* "vn x y z", kept as given (not normalized). */
static lobj_result parse_normal(obj_parser *ps, const char *p, const char *end)
{
    real c[3];
    lobj_result r = lobj__parse_reals(&p, end, c, 3, 3);
    if (r != LOBJ_OK)
        return r;
    if (ps->nnormals >= UINT32_MAX - 1)
        return LOBJ_ERR_PARSE;
    if (!lobj__reserve(ps->lobj, (void **)&ps->normals, &ps->cap_normals,
                       ps->nnormals + 1, sizeof *ps->normals))
        return LOBJ_ERR_OUT_OF_MEMORY;
    ps->normals[ps->nnormals++] = lobj_vec3_make(c[0], c[1], c[2]);
    return LOBJ_OK;
}

static lobj_result parse_face(obj_parser *ps, const char *p, const char *end)
{
    size_t n = 0;
    const char *tok;
    size_t len;
    while (lobj__next_token(&p, end, &tok, &len)) {
        if (!lobj__reserve(ps->lobj, (void **)&ps->poly, &ps->cap_poly, n + 1,
                           sizeof *ps->poly))
            return LOBJ_ERR_OUT_OF_MEMORY;
        if (!parse_corner(ps, tok, len, &ps->poly[n]))
            return LOBJ_ERR_PARSE;
        n++;
    }
    if (n < 3)
        return LOBJ_ERR_PARSE;
    /* Fan: (0, k, k + 1). */
    size_t need = ps->nidx + 3 * (n - 2);
    if (!lobj__reserve(ps->lobj, (void **)&ps->idx, &ps->cap_idx, need,
                       sizeof *ps->idx) ||
        !lobj__reserve(ps->lobj, (void **)&ps->uv_idx, &ps->cap_uv_idx, need,
                       sizeof *ps->uv_idx) ||
        !lobj__reserve(ps->lobj, (void **)&ps->n_idx, &ps->cap_n_idx, need,
                       sizeof *ps->n_idx) ||
        !lobj__reserve(ps->lobj, (void **)&ps->tri_slot, &ps->cap_tri_slot, need / 3,
                       sizeof *ps->tri_slot))
        return LOBJ_ERR_OUT_OF_MEMORY;
    for (size_t k = 1; k + 1 < n; k++) {
        const obj_corner *tri[3] = { &ps->poly[0], &ps->poly[k], &ps->poly[k + 1] };
        ps->tri_slot[ps->nidx / 3] = ps->cur_slot;
        for (int j = 0; j < 3; j++) {
            ps->idx[ps->nidx] = tri[j]->v;
            ps->uv_idx[ps->nidx] = tri[j]->t;
            ps->n_idx[ps->nidx] = tri[j]->n;
            ps->nidx++;
        }
    }
    return LOBJ_OK;
}

/* "usemtl name": the name is the rest of the line, trimmed. Faces after it
 * use that slot; a name seen before reuses its slot. */
static lobj_result parse_usemtl(obj_parser *ps, const char *s, const char *e)
{
    lobj__trim(&s, &e);
    size_t n = (size_t)(e - s);
    if (n == 0)
        return LOBJ_ERR_PARSE;
    for (size_t i = 0; i < ps->nslots; i++) {
        const char *name = ps->slot_pool + ps->slots[i];
        if (strncmp(name, s, n) == 0 && name[n] == '\0') {
            ps->cur_slot = (uint32_t)i;
            return LOBJ_OK;
        }
    }
    if (ps->nslots >= UINT32_MAX - 1 || n > SIZE_MAX - ps->slot_pool_len - 1)
        return LOBJ_ERR_PARSE;
    if (!lobj__reserve(ps->lobj, (void **)&ps->slots, &ps->cap_slots, ps->nslots + 1,
                       sizeof *ps->slots) ||
        !lobj__reserve(ps->lobj, (void **)&ps->slot_pool, &ps->cap_slot_pool,
                       ps->slot_pool_len + n + 1, 1))
        return LOBJ_ERR_OUT_OF_MEMORY;
    memcpy(ps->slot_pool + ps->slot_pool_len, s, n);
    ps->slot_pool[ps->slot_pool_len + n] = '\0';
    ps->slots[ps->nslots] = ps->slot_pool_len;
    ps->slot_pool_len += n + 1;
    ps->cur_slot = (uint32_t)ps->nslots++;
    return LOBJ_OK;
}

/* "mtllib file [file ...]". The spec separates several names with
 * whitespace, but exporters also write single names that contain spaces,
 * so the whole rest of the line (trimmed) is kept here and split only when
 * it is loaded (see load_mtllib_line). An empty mtllib is ignored. */
static lobj_result parse_mtllib(obj_parser *ps, const char *p, const char *end)
{
    lobj__trim(&p, &end);
    size_t len = (size_t)(end - p);
    if (len == 0)
        return LOBJ_OK;
    if (len > SIZE_MAX - ps->libs_len - 1 ||
        !lobj__reserve(ps->lobj, (void **)&ps->libs, &ps->cap_libs,
                       ps->libs_len + len + 1, 1))
        return LOBJ_ERR_OUT_OF_MEMORY;
    memcpy(ps->libs + ps->libs_len, p, len);
    ps->libs[ps->libs_len + len] = '\0';
    ps->libs_len += len + 1;
    ps->nlibs++;
    return LOBJ_OK;
}

static lobj_result parse(obj_parser *ps, const char *text, size_t length)
{
    const char *p = text, *end = text + length, *line, *line_end;
    while (lobj__next_line(&p, end, &line, &line_end)) {
        const char *q = line, *tok;
        size_t len;
        lobj_result r = LOBJ_OK;
        if (lobj__next_token(&q, line_end, &tok, &len)) {
            if (lobj__token_is(tok, len, "v"))
                r = parse_vertex(ps, q, line_end);
            else if (lobj__token_is(tok, len, "vt"))
                r = parse_uv(ps, q, line_end);
            else if (lobj__token_is(tok, len, "vn"))
                r = parse_normal(ps, q, line_end);
            else if (lobj__token_is(tok, len, "f"))
                r = parse_face(ps, q, line_end);
            else if (lobj__token_is(tok, len, "usemtl"))
                r = parse_usemtl(ps, q, line_end);
            else if (lobj__token_is(tok, len, "mtllib"))
                r = parse_mtllib(ps, q, line_end);
            /* Anything else (o, g, s, ...) is ignored. */
        }
        if (r != LOBJ_OK)
            return r;
    }
    if (ps->nidx == 0)
        return LOBJ_ERR_PARSE;
    for (size_t i = 0; i < ps->nidx; i++)
        if (ps->idx[i] >= ps->nverts ||
            (ps->uv_idx[i] != LOBJ_MESH_NO_INDEX && ps->uv_idx[i] >= ps->nuvs) ||
            (ps->n_idx[i] != LOBJ_MESH_NO_INDEX && ps->n_idx[i] >= ps->nnormals))
            return LOBJ_ERR_PARSE;
    return LOBJ_OK;
}

static void parser_free(obj_parser *ps)
{
    lobj_ctx *lobj = ps->lobj;
    lobj__free(lobj, ps->verts);
    lobj__free(lobj, ps->uvs);
    lobj__free(lobj, ps->normals);
    lobj__free(lobj, ps->idx);
    lobj__free(lobj, ps->uv_idx);
    lobj__free(lobj, ps->n_idx);
    lobj__free(lobj, ps->poly);
    lobj__free(lobj, ps->slot_pool);
    lobj__free(lobj, ps->slots);
    lobj__free(lobj, ps->tri_slot);
    lobj__free(lobj, ps->libs);
}

/* Parses text into a mesh, leaving the parser (with its mtllib names) for
 * the caller to free with parser_free. */
static lobj_result parse_to_mesh(obj_parser *ps, lobj_ctx *lobj, const char *text,
                                 size_t length, lobj_shape *out)
{
    memset(ps, 0, sizeof *ps);
    ps->lobj = lobj;
    ps->cur_slot = LOBJ_MESH_NO_INDEX;
    lobj_result r = text ? parse(ps, text, length) : LOBJ_ERR_PARSE;
    if (r != LOBJ_OK)
        return r;

    /* UVs, normals and material slots are kept when the file has any. */
    lobj_mesh_desc d;
    memset(&d, 0, sizeof d);
    d.vertices = ps->verts;
    d.vertex_count = ps->nverts;
    d.indices = ps->idx;
    d.index_count = ps->nidx;
    if (ps->nuvs > 0) {
        d.uvs = ps->uvs;
        d.uv_count = ps->nuvs;
        d.uv_indices = ps->uv_idx;
    }
    if (ps->nnormals > 0) {
        d.normals = ps->normals;
        d.normal_count = ps->nnormals;
        d.normal_indices = ps->n_idx;
    }
    const char **names = NULL;
    if (ps->nslots > 0) {
        names = lobj__alloc_array(lobj, ps->nslots, sizeof *names);
        if (!names)
            return LOBJ_ERR_OUT_OF_MEMORY;
        for (size_t i = 0; i < ps->nslots; i++)
            names[i] = ps->slot_pool + ps->slots[i];
        d.material_names = names;
        d.material_count = ps->nslots;
        d.material_indices = ps->tri_slot;
    }
    lobj_mesh_create_from_desc(lobj, &d, out, &r);
    lobj__free(lobj, (void *)names);
    return r;
}

void lobj_mesh_parse_obj(lobj_ctx *lobj, const char *text, size_t length,
                         lobj_shape *out, lobj_result *err)
{
    assert(lobj != NULL && out != NULL && err != NULL);
    *out = lobj_shape_none();
    if (!text && length > 0) {
        *err = LOBJ_ERR_INVALID_ARG;
        return;
    }
    obj_parser ps;
    *err = parse_to_mesh(&ps, lobj, text, length, out);
    parser_free(&ps);
}

void lobj_mesh_load_obj(lobj_ctx *lobj, const char *path, lobj_shape *out,
                        lobj_result *err)
{
    assert(lobj != NULL && out != NULL && err != NULL);
    *out = lobj_shape_none();
    if (!path) {
        *err = LOBJ_ERR_INVALID_ARG;
        return;
    }
    char *buf;
    size_t len;
    *err = lobj__read_file(lobj, path, &buf, &len);
    if (*err != LOBJ_OK)
        return;
    lobj_mesh_parse_obj(lobj, buf, len, out, err);
    lobj__free(lobj, buf);
}

/* Length of the directory part of path, including its last separator. */
static size_t dir_length(const char *path)
{
    size_t n = 0;
    for (size_t i = 0; path[i]; i++)
        if (path[i] == '/' || path[i] == '\\')
            n = i + 1;
    return n;
}

/* True if [name, name + n) is an absolute path, or a Windows path with a
 * drive (C:\x, C:x), which must not be joined to the OBJ's directory. */
static bool is_absolute(const char *name, size_t n)
{
    if (n >= 1 && (name[0] == '/' || name[0] == '\\'))
        return true;
    return n >= 2 && name[1] == ':' &&
           ((name[0] >= 'A' && name[0] <= 'Z') || (name[0] >= 'a' && name[0] <= 'z'));
}

/* Reads the MTL file [name, name + n), relative to the first dir bytes of
 * obj_path unless it is absolute, and adds its materials to b. */
static lobj_result load_mtl_file(lobj__mtl_builder *b, lobj_ctx *lobj,
                                 const char *obj_path, size_t dir, const char *name,
                                 size_t n)
{
    if (is_absolute(name, n))
        dir = 0;
    if (n > SIZE_MAX - dir - 1)
        return LOBJ_ERR_OUT_OF_MEMORY;
    char *path = lobj__alloc(lobj, dir + n + 1);
    if (!path)
        return LOBJ_ERR_OUT_OF_MEMORY;
    memcpy(path, obj_path, dir);
    memcpy(path + dir, name, n);
    path[dir + n] = '\0';
    char *buf;
    size_t len;
    lobj_result r = lobj__read_file(lobj, path, &buf, &len);
    lobj__free(lobj, path);
    if (r == LOBJ_OK) {
        r = lobj__mtl_builder_add(b, buf, len);
        lobj__free(lobj, buf);
    }
    return r;
}

/* One mtllib line: first the whole line as one file name (exporters write
 * names with spaces); if that file cannot be opened and the line has more
 * than one word, each word as its own file (the spec's form). */
static lobj_result load_mtllib_line(lobj__mtl_builder *b, lobj_ctx *lobj,
                                    const char *obj_path, size_t dir, const char *line)
{
    size_t n = strlen(line);
    lobj_result r = load_mtl_file(b, lobj, obj_path, dir, line, n);
    bool several = false;
    for (size_t i = 0; i < n; i++)
        if (lobj__is_space(line[i]))
            several = true;
    if (r != LOBJ_ERR_IO || !several)
        return r;
    const char *p = line, *end = line + n, *tok;
    size_t len;
    while (lobj__next_token(&p, end, &tok, &len)) {
        r = load_mtl_file(b, lobj, obj_path, dir, tok, len);
        if (r != LOBJ_OK)
            return r;
    }
    return LOBJ_OK;
}

/* Reads every mtllib file named by the parser, relative to the directory
 * of obj_path, into one library. */
static lobj_result load_libraries(lobj_ctx *lobj, const obj_parser *ps,
                                  const char *obj_path, lobj_mtl **out)
{
    lobj__mtl_builder *b = lobj__mtl_builder_create(lobj);
    if (!b)
        return LOBJ_ERR_OUT_OF_MEMORY;
    size_t dir = dir_length(obj_path);
    const char *line = ps->libs;
    for (size_t i = 0; i < ps->nlibs; i++, line += strlen(line) + 1) {
        lobj_result r = load_mtllib_line(b, lobj, obj_path, dir, line);
        if (r != LOBJ_OK) {
            lobj__mtl_builder_destroy(b);
            return r;
        }
    }
    return lobj__mtl_builder_finish(b, out);
}

void lobj_mesh_load_obj_with_mtl(lobj_ctx *lobj, const char *path, lobj_shape *out,
                                 lobj_mtl **mtl, lobj_result *err)
{
    assert(lobj != NULL && out != NULL && mtl != NULL && err != NULL);
    *out = lobj_shape_none();
    *mtl = NULL;
    if (!path) {
        *err = LOBJ_ERR_INVALID_ARG;
        return;
    }
    char *buf;
    size_t len;
    *err = lobj__read_file(lobj, path, &buf, &len);
    if (*err != LOBJ_OK)
        return;
    obj_parser ps;
    *err = parse_to_mesh(&ps, lobj, buf, len, out);
    lobj__free(lobj, buf);
    if (*err == LOBJ_OK) {
        *err = load_libraries(lobj, &ps, path, mtl);
        if (*err != LOBJ_OK) {
            lobj_result e2;
            lobj_shape_unref(lobj, out, &e2);
        }
    }
    parser_free(&ps);
}
