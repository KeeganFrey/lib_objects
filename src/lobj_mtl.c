/* Wavefront MTL material libraries (design note §7.1). */
#include "lobj_internal.h"

#include <assert.h>

#define NO_STRING SIZE_MAX

/* A material while parsing: strings are offsets into the builder's pool. */
typedef struct {
    size_t    name;        /* offset of a NUL-terminated string */
    size_t    diffuse_map; /* offset, or NO_STRING */
    lobj_vec4 color;
} mtl_entry;

struct lobj__mtl_builder {
    lobj_ctx  *lobj;
    mtl_entry *entries;
    size_t     count, cap;
    char      *pool; /* NUL-terminated strings */
    size_t     pool_len, pool_cap;
};

lobj__mtl_builder *lobj__mtl_builder_create(lobj_ctx *lobj)
{
    lobj__mtl_builder *b = lobj__alloc(lobj, sizeof *b);
    if (b) {
        memset(b, 0, sizeof *b);
        b->lobj = lobj;
    }
    return b;
}

void lobj__mtl_builder_destroy(lobj__mtl_builder *b)
{
    if (!b)
        return;
    lobj__free(b->lobj, b->entries);
    lobj__free(b->lobj, b->pool);
    lobj__free(b->lobj, b);
}

/* Copies [s, e) into the pool with a NUL; returns its offset, or NO_STRING
 * if out of memory. */
static size_t add_string(lobj__mtl_builder *b, const char *s, const char *e)
{
    size_t n = (size_t)(e - s);
    if (n > SIZE_MAX - b->pool_len - 1 ||
        !lobj__reserve(b->lobj, (void **)&b->pool, &b->pool_cap, b->pool_len + n + 1, 1))
        return NO_STRING;
    size_t off = b->pool_len;
    memcpy(b->pool + off, s, n);
    b->pool[off + n] = '\0';
    b->pool_len += n + 1;
    return off;
}

/* Number of numeric arguments an option of map_Kd takes: {min, max}. An
 * unknown option takes none. */
static void option_arity(const char *tok, size_t len, int *min, int *max)
{
    static const char *const one[] = { "-blendu", "-blendv", "-bm",     "-boost",
                                       "-cc",     "-clamp",  "-imfchan", "-texres",
                                       "-type" };
    *min = *max = 0;
    for (size_t i = 0; i < sizeof one / sizeof one[0]; i++)
        if (lobj__token_is(tok, len, one[i])) {
            *min = *max = 1;
            return;
        }
    if (lobj__token_is(tok, len, "-mm")) {
        *min = *max = 2;
    } else if (lobj__token_is(tok, len, "-o") || lobj__token_is(tok, len, "-s") ||
               lobj__token_is(tok, len, "-t")) {
        *min = 1;
        *max = 3;
    }
}

/* "map_Kd [options] file": skips the options and returns the file name
 * (the rest of the line, trimmed) in [*fs, *fe). */
static lobj_result parse_map(const char *p, const char *end, const char **fs,
                             const char **fe)
{
    for (;;) {
        const char *q = p, *tok;
        size_t len;
        if (!lobj__next_token(&q, end, &tok, &len))
            return LOBJ_ERR_PARSE; /* no file name */
        if (tok[0] != '-' || len < 2)
            break;
        int min, max;
        option_arity(tok, len, &min, &max);
        p = q;
        for (int k = 0; k < max; k++) {
            /* Arguments of -clamp, -imfchan, -type, ... are words, not
             * numbers, so for one-argument options any token is taken;
             * optional ones (beyond min) must be numbers. */
            const char *a;
            size_t alen;
            double d;
            q = p;
            if (!lobj__next_token(&q, end, &a, &alen)) {
                if (k < min)
                    return LOBJ_ERR_PARSE;
                break;
            }
            if (k >= min && !lobj__parse_number(a, alen, &d))
                break;
            p = q;
        }
    }
    *fs = p;
    *fe = end;
    lobj__trim(fs, fe);
    return *fs < *fe ? LOBJ_OK : LOBJ_ERR_PARSE;
}

lobj_result lobj__mtl_builder_add(lobj__mtl_builder *b, const char *text, size_t length)
{
    const char *p = text, *end = text + length, *line, *line_end;
    mtl_entry *cur = NULL;
    while (lobj__next_line(&p, end, &line, &line_end)) {
        const char *q = line, *tok;
        size_t len;
        if (!lobj__next_token(&q, line_end, &tok, &len))
            continue;

        if (lobj__token_is(tok, len, "newmtl")) {
            const char *s = q, *e = line_end;
            lobj__trim(&s, &e);
            if (s == e)
                return LOBJ_ERR_PARSE;
            if (!lobj__reserve(b->lobj, (void **)&b->entries, &b->cap, b->count + 1,
                               sizeof *b->entries))
                return LOBJ_ERR_OUT_OF_MEMORY;
            size_t name = add_string(b, s, e);
            if (name == NO_STRING)
                return LOBJ_ERR_OUT_OF_MEMORY;
            cur = &b->entries[b->count++];
            cur->name = name;
            cur->diffuse_map = NO_STRING;
            cur->color = lobj_vec4_make(1, 1, 1, 1);
            continue;
        }

        bool kd = lobj__token_is(tok, len, "Kd");
        bool d = lobj__token_is(tok, len, "d");
        bool tr = lobj__token_is(tok, len, "Tr");
        bool map = lobj__token_is(tok, len, "map_Kd");
        if (!kd && !d && !tr && !map)
            continue; /* Ka, Ks, Ns, illum, other maps, ... */
        if (!cur)
            return LOBJ_ERR_PARSE; /* before the first newmtl */

        if (kd) {
            /* "Kd spectral file [factor]" and "Kd xyz x [y z]" give the color
             * in forms this library does not convert; the line is skipped
             * and the color stays as it was, so one such material does not
             * fail the whole file. */
            const char *q2 = q, *t2;
            size_t l2;
            if (lobj__next_token(&q2, line_end, &t2, &l2) &&
                (lobj__token_is(t2, l2, "spectral") || lobj__token_is(t2, l2, "xyz")))
                continue;
            real c[3];
            lobj_result r = lobj__parse_reals(&q, line_end, c, 1, 1);
            if (r != LOBJ_OK)
                return r;
            q2 = q;
            if (lobj__next_token(&q2, line_end, &t2, &l2)) {
                r = lobj__parse_reals(&q, line_end, c + 1, 2, 2);
                if (r != LOBJ_OK)
                    return r;
            } else {
                c[1] = c[2] = c[0];
            }
            cur->color.x = c[0];
            cur->color.y = c[1];
            cur->color.z = c[2];
        } else if (d || tr) {
            const char *q2 = q, *t2;
            size_t l2;
            if (d && lobj__next_token(&q2, line_end, &t2, &l2) &&
                lobj__token_is(t2, l2, "-halo"))
                q = q2;
            real a;
            lobj_result r = lobj__parse_reals(&q, line_end, &a, 1, 1);
            if (r != LOBJ_OK)
                return r;
            cur->color.w = d ? a : 1 - a;
        } else {
            const char *fs, *fe;
            lobj_result r = parse_map(q, line_end, &fs, &fe);
            if (r != LOBJ_OK)
                return r;
            size_t off = add_string(b, fs, fe);
            if (off == NO_STRING)
                return LOBJ_ERR_OUT_OF_MEMORY;
            cur->diffuse_map = off; /* only newmtl moves the entries */
        }
    }
    return LOBJ_OK;
}

lobj_result lobj__mtl_builder_finish(lobj__mtl_builder *b, lobj_mtl **out)
{
    *out = NULL;
    lobj_ctx *lobj = b->lobj;
    size_t n = b->count;
    /* One block: struct, materials (aligned for their type), strings. */
    size_t bytes = sizeof(lobj_mtl), mat_off = 0, pool_off = 0;
    lobj_mtl *m = NULL;
    if (lobj__layout(&bytes, &mat_off, n, sizeof(lobj_mtl_material),
                     _Alignof(lobj_mtl_material)) &&
        lobj__layout(&bytes, &pool_off, b->pool_len, 1, 1))
        m = lobj__alloc(lobj, bytes);
    if (!m) {
        lobj__mtl_builder_destroy(b);
        return LOBJ_ERR_OUT_OF_MEMORY;
    }
    m->lobj = lobj;
    m->count = n;
    m->materials = (lobj_mtl_material *)((char *)m + mat_off);
    char *pool = (char *)m + pool_off;
    if (b->pool_len)
        memcpy(pool, b->pool, b->pool_len);
    for (size_t i = 0; i < n; i++) {
        const mtl_entry *e = &b->entries[i];
        m->materials[i].name = pool + e->name;
        m->materials[i].color = e->color;
        m->materials[i].diffuse_map =
            e->diffuse_map == NO_STRING ? NULL : pool + e->diffuse_map;
    }
    lobj__object_created(lobj);
    lobj__mtl_builder_destroy(b);
    *out = m;
    return LOBJ_OK;
}

void lobj_mtl_parse(lobj_ctx *lobj, const char *text, size_t length, lobj_mtl **out,
                    lobj_result *err)
{
    assert(lobj != NULL && out != NULL && err != NULL);
    *out = NULL;
    if (!text && length > 0) {
        *err = LOBJ_ERR_INVALID_ARG;
        return;
    }
    lobj__mtl_builder *b = lobj__mtl_builder_create(lobj);
    if (!b) {
        *err = LOBJ_ERR_OUT_OF_MEMORY;
        return;
    }
    *err = text ? lobj__mtl_builder_add(b, text, length) : LOBJ_OK;
    if (*err != LOBJ_OK) {
        lobj__mtl_builder_destroy(b);
        return;
    }
    *err = lobj__mtl_builder_finish(b, out);
}

void lobj_mtl_load(lobj_ctx *lobj, const char *path, lobj_mtl **out, lobj_result *err)
{
    assert(lobj != NULL && out != NULL && err != NULL);
    *out = NULL;
    if (!path) {
        *err = LOBJ_ERR_INVALID_ARG;
        return;
    }
    char *buf;
    size_t len;
    *err = lobj__read_file(lobj, path, &buf, &len);
    if (*err != LOBJ_OK)
        return;
    lobj_mtl_parse(lobj, buf, len, out, err);
    lobj__free(lobj, buf);
}

void lobj_mtl_destroy(lobj_ctx *lobj, lobj_mtl *mtl)
{
    if (!mtl)
        return;
    assert(mtl->lobj == lobj); /* §4.4 rule 2 */
    lobj__object_destroyed(mtl->lobj);
    lobj__free(mtl->lobj, mtl);
    (void)lobj;
}

size_t lobj_mtl_count(const lobj_mtl *mtl) { return mtl->count; }

const lobj_mtl_material *lobj_mtl_materials(const lobj_mtl *mtl) { return mtl->materials; }

const lobj_mtl_material *lobj_mtl_find(const lobj_mtl *mtl, const char *name)
{
    if (!name)
        return NULL;
    for (size_t i = 0; i < mtl->count; i++)
        if (strcmp(mtl->materials[i].name, name) == 0)
            return &mtl->materials[i];
    return NULL;
}
