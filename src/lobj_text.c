/* Text helpers shared by the OBJ and MTL parsers: lines, tokens, numbers and
 * reading whole files. */
#if defined(_MSC_VER) && !defined(_CRT_SECURE_NO_WARNINGS)
#define _CRT_SECURE_NO_WARNINGS /* fopen is fine here */
#endif

#include "lobj_internal.h"

#include <math.h>
#include <stdio.h>

static bool is_digit(char c) { return c >= '0' && c <= '9'; }

bool lobj__next_line(const char **p, const char *end, const char **line,
                     const char **line_end)
{
    const char *s = *p;
    if (s >= end)
        return false;
    const char *eol = s;
    while (eol < end && *eol != '\n' && *eol != '\r')
        eol++;
    const char *e = eol;
    for (const char *c = s; c < eol; c++)
        if (*c == '#') {
            e = c;
            break;
        }
    *line = s;
    *line_end = e;
    if (eol < end && *eol == '\r')
        eol++;
    if (eol < end && *eol == '\n')
        eol++;
    *p = eol;
    return true;
}

bool lobj__next_token(const char **p, const char *end, const char **tok, size_t *len)
{
    const char *s = *p;
    while (s < end && lobj__is_space(*s))
        s++;
    if (s == end)
        return false;
    const char *e = s;
    while (e < end && !lobj__is_space(*e))
        e++;
    *tok = s;
    *len = (size_t)(e - s);
    *p = e;
    return true;
}

bool lobj__token_is(const char *tok, size_t len, const char *word)
{
    size_t n = strlen(word);
    return len == n && memcmp(tok, word, n) == 0;
}

void lobj__trim(const char **s, const char **e)
{
    while (*s < *e && lobj__is_space(**s))
        (*s)++;
    while (*e > *s && lobj__is_space((*e)[-1]))
        (*e)--;
}

bool lobj__parse_number(const char *s, size_t len, double *out)
{
    /* [+-] digits [. digits] [(e|E) [+-] digits], at least one mantissa
     * digit. Up to 19 significant digits are kept, which is more than
     * double precision needs. */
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

lobj_result lobj__parse_reals(const char **p, const char *end, real *c, int count,
                              int required)
{
    for (int k = 0; k < count; k++) {
        const char *tok;
        size_t len;
        double d;
        if (!lobj__next_token(p, end, &tok, &len)) {
            if (k < required)
                return LOBJ_ERR_PARSE;
            c[k] = 0;
            continue;
        }
        if (!lobj__parse_number(tok, len, &d))
            return LOBJ_ERR_PARSE;
        c[k] = lobj__real_from_double(d);
        if (!lobj_real_is_finite(c[k]))
            return LOBJ_ERR_PARSE; /* overflows `real` */
    }
    return LOBJ_OK;
}

lobj_result lobj__read_file(lobj_ctx *lobj, const char *path, char **buf_out,
                            size_t *len_out)
{
    *buf_out = NULL;
    *len_out = 0;
    FILE *f = fopen(path, "rb");
    if (!f)
        return LOBJ_ERR_IO;

    /* Read in chunks (works for files of unknown size, such as pipes). */
    char *buf = NULL;
    size_t len = 0, cap = 0;
    lobj_result r = LOBJ_OK;
    for (;;) {
        if (!lobj__reserve(lobj, (void **)&buf, &cap, len + 65536, 1)) {
            r = LOBJ_ERR_OUT_OF_MEMORY;
            break;
        }
        size_t n = fread(buf + len, 1, cap - len, f);
        len += n;
        if (n == 0) {
            if (ferror(f))
                r = LOBJ_ERR_IO;
            break;
        }
    }
    fclose(f);
    if (r != LOBJ_OK) {
        lobj__free(lobj, buf);
        return r;
    }
    *buf_out = buf;
    *len_out = len;
    return LOBJ_OK;
}
