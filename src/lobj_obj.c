/* Wavefront OBJ loading (design note §6.1, phase 3). */
#if defined(_MSC_VER) && !defined(_CRT_SECURE_NO_WARNINGS)
#define _CRT_SECURE_NO_WARNINGS /* fopen is fine here */
#endif

#include "lobj_internal.h"

#include "lib_objects/lobj_obj.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

typedef struct {
    lobj_ctx  *lobj;
    lobj_vec3 *verts;
    size_t     nverts, cap_verts;
    uint32_t  *idx;
    size_t     nidx, cap_idx;
    uint32_t  *poly; /* vertex indices of the current face */
    size_t     cap_poly;
} obj_parser;

static bool is_space(char c) { return c == ' ' || c == '\t' || c == '\v' || c == '\f'; }
static bool is_digit(char c) { return c >= '0' && c <= '9'; }

/* Next whitespace-separated token in [*p, end); false at the end. */
static bool next_token(const char **p, const char *end, const char **tok, size_t *len)
{
    const char *s = *p;
    while (s < end && is_space(*s))
        s++;
    if (s == end)
        return false;
    const char *e = s;
    while (e < end && !is_space(*e))
        e++;
    *tok = s;
    *len = (size_t)(e - s);
    *p = e;
    return true;
}

static bool token_is(const char *tok, size_t len, const char *word)
{
    size_t n = strlen(word);
    return len == n && memcmp(tok, word, n) == 0;
}

/* Decimal number: [+-] digits [. digits] [(e|E) [+-] digits], at least one
 * mantissa digit. Locale-independent. Up to 19 significant digits are
 * kept, which is more than double precision needs. */
static bool parse_number(const char *s, size_t len, double *out)
{
    const char *e = s + len;
    bool neg = false;
    if (s < e && (*s == '+' || *s == '-'))
        neg = *s++ == '-';
    uint64_t mant = 0;
    int digits = 0, exp10 = 0;
    bool any = false;
    for (; s < e && is_digit(*s); s++, any = true) {
        if (digits < 19) {
            mant = mant * 10 + (uint64_t)(*s - '0');
            if (mant)
                digits++;
        } else {
            exp10++;
        }
    }
    if (s < e && *s == '.') {
        for (s++; s < e && is_digit(*s); s++, any = true) {
            if (digits < 19) {
                mant = mant * 10 + (uint64_t)(*s - '0');
                if (mant)
                    digits++;
                exp10--;
            }
        }
    }
    if (!any)
        return false;
    if (s < e && (*s == 'e' || *s == 'E')) {
        s++;
        bool eneg = false;
        if (s < e && (*s == '+' || *s == '-'))
            eneg = *s++ == '-';
        if (s == e || !is_digit(*s))
            return false;
        int x = 0;
        for (; s < e && is_digit(*s); s++)
            if (x < 100000)
                x = x * 10 + (*s - '0');
        exp10 += eneg ? -x : x;
    }
    if (s != e)
        return false;
    double v = (double)mant;
    if (mant != 0 && exp10 != 0) {
        /* Split very negative exponents so 10^exp10 does not underflow
         * before the mantissa is applied. */
        if (exp10 < -300) {
            v *= 1e-300;
            exp10 += 300;
        }
        v *= pow(10.0, exp10);
    }
    *out = neg ? -v : v;
    return true;
}

/* A texture or normal index field: an optional '-' and at least one digit.
 * Its value is not used. */
static bool valid_ref_field(const char *s, const char *e)
{
    if (s < e && *s == '-')
        s++;
    if (s == e)
        return false;
    for (; s < e; s++)
        if (!is_digit(*s))
            return false;
    return true;
}

/* Vertex reference "i", "i/t", "i//n" or "i/t/n": resolves i to a 0-based
 * index. Positive indices may refer to vertices defined later; they are
 * checked once the whole file has been read. The t and n fields are
 * checked for form only: t may be empty only when n follows ("i//n"). */
static bool parse_index(const char *s, size_t len, size_t nverts, uint32_t *out)
{
    const char *end = s + len, *e = s;
    while (e < end && *e != '/')
        e++;
    if (e < end) {
        const char *t = e + 1, *te = t;
        while (te < end && *te != '/')
            te++;
        if (te == end) { /* i/t */
            if (!valid_ref_field(t, te))
                return false;
        } else {         /* i/t/n or i//n */
            const char *n = te + 1, *ne = n;
            while (ne < end && *ne != '/')
                ne++;
            if (ne != end || (t != te && !valid_ref_field(t, te)) ||
                !valid_ref_field(n, ne))
                return false;
        }
    }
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
        if (v > nverts)
            return false;
        *out = (uint32_t)(nverts - v);
    } else {
        *out = (uint32_t)(v - 1);
    }
    return true;
}

static lobj_result parse_vertex(obj_parser *ps, const char *p, const char *end)
{
    real c[3];
    for (int k = 0; k < 3; k++) {
        const char *tok;
        size_t len;
        double d;
        if (!next_token(&p, end, &tok, &len) || !parse_number(tok, len, &d))
            return LOBJ_ERR_PARSE;
        c[k] = lobj__real_from_double(d);
        if (!lobj_real_is_finite(c[k]))
            return LOBJ_ERR_PARSE; /* overflows `real` */
    }
    /* Further components (w, vertex colors) are ignored. */
    if (ps->nverts >= UINT32_MAX)
        return LOBJ_ERR_PARSE;
    if (!lobj__reserve(ps->lobj, (void **)&ps->verts, &ps->cap_verts, ps->nverts + 1,
                       sizeof *ps->verts))
        return LOBJ_ERR_OUT_OF_MEMORY;
    ps->verts[ps->nverts++] = lobj_vec3_make(c[0], c[1], c[2]);
    return LOBJ_OK;
}

static lobj_result parse_face(obj_parser *ps, const char *p, const char *end)
{
    size_t n = 0;
    const char *tok;
    size_t len;
    while (next_token(&p, end, &tok, &len)) {
        if (!lobj__reserve(ps->lobj, (void **)&ps->poly, &ps->cap_poly, n + 1,
                           sizeof *ps->poly))
            return LOBJ_ERR_OUT_OF_MEMORY;
        if (!parse_index(tok, len, ps->nverts, &ps->poly[n]))
            return LOBJ_ERR_PARSE;
        n++;
    }
    if (n < 3)
        return LOBJ_ERR_PARSE;
    /* Fan: (0, k, k + 1). */
    if (!lobj__reserve(ps->lobj, (void **)&ps->idx, &ps->cap_idx,
                       ps->nidx + 3 * (n - 2), sizeof *ps->idx))
        return LOBJ_ERR_OUT_OF_MEMORY;
    for (size_t k = 1; k + 1 < n; k++) {
        ps->idx[ps->nidx++] = ps->poly[0];
        ps->idx[ps->nidx++] = ps->poly[k];
        ps->idx[ps->nidx++] = ps->poly[k + 1];
    }
    return LOBJ_OK;
}

static lobj_result parse(obj_parser *ps, const char *text, size_t length)
{
    const char *p = text, *end = text + length;
    while (p < end) {
        /* One line, without its terminator (\n, \r\n or \r) or comment. */
        const char *eol = p;
        while (eol < end && *eol != '\n' && *eol != '\r')
            eol++;
        const char *line_end = eol;
        for (const char *c = p; c < eol; c++)
            if (*c == '#') {
                line_end = c;
                break;
            }

        const char *q = p, *tok;
        size_t len;
        lobj_result r = LOBJ_OK;
        if (next_token(&q, line_end, &tok, &len)) {
            if (token_is(tok, len, "v"))
                r = parse_vertex(ps, q, line_end);
            else if (token_is(tok, len, "f"))
                r = parse_face(ps, q, line_end);
            /* Anything else (vt, vn, o, g, s, usemtl, ...) is ignored. */
        }
        if (r != LOBJ_OK)
            return r;

        p = eol;
        if (p < end && *p == '\r')
            p++;
        if (p < end && *p == '\n')
            p++;
    }
    if (ps->nidx == 0)
        return LOBJ_ERR_PARSE;
    for (size_t i = 0; i < ps->nidx; i++)
        if (ps->idx[i] >= ps->nverts)
            return LOBJ_ERR_PARSE;
    return LOBJ_OK;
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
    memset(&ps, 0, sizeof ps);
    ps.lobj = lobj;
    *err = text ? parse(&ps, text, length) : LOBJ_ERR_PARSE;
    if (*err == LOBJ_OK)
        lobj_mesh_create(lobj, ps.verts, ps.nverts, ps.idx, ps.nidx, out, err);
    lobj__free(lobj, ps.verts);
    lobj__free(lobj, ps.idx);
    lobj__free(lobj, ps.poly);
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
    FILE *f = fopen(path, "rb");
    if (!f) {
        *err = LOBJ_ERR_IO;
        return;
    }

    /* Read in chunks (works for files of unknown size, such as pipes). */
    char *buf = NULL;
    size_t len = 0, cap = 0;
    *err = LOBJ_OK;
    for (;;) {
        if (!lobj__reserve(lobj, (void **)&buf, &cap, len + 65536, 1)) {
            *err = LOBJ_ERR_OUT_OF_MEMORY;
            break;
        }
        size_t n = fread(buf + len, 1, cap - len, f);
        len += n;
        if (n == 0) {
            if (ferror(f))
                *err = LOBJ_ERR_IO;
            break;
        }
    }
    fclose(f);
    if (*err == LOBJ_OK)
        lobj_mesh_parse_obj(lobj, buf ? buf : "", len, out, err);
    lobj__free(lobj, buf);
}
