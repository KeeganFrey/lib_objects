/* Convex hull construction (Quickhull) and its mass properties
 * (design note §8, §9.2).
 *
 * Whether a point is in front of a face is decided with an exact
 * orientation test (below) on the original coordinates, not a distance
 * tolerance. A tolerance lets nearly coplanar faces meet at slightly reflex
 * edges, and on large flat regions those can turn a later triangle inside
 * out; with exact signs the hull under construction is always exactly
 * convex, so that cannot happen. Everything else works on an approximate
 * copy of the points scaled to about unit size: plane normals and
 * distances, which only pick the furthest point and so only affect the
 * order of work, and a tolerance used once, to reject input that is nearly
 * coincident, collinear or coplanar. The stored vertices are the original
 * input points. */
#include "lobj_internal.h"

#include <assert.h>
#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdbool.h>

typedef struct { double x, y, z; } dvec;

static dvec dv(lobj_vec3 v) { dvec r = { v.x, v.y, v.z }; return r; }
static dvec dsub(dvec a, dvec b) { dvec r = { a.x - b.x, a.y - b.y, a.z - b.z }; return r; }
static dvec dadd(dvec a, dvec b) { dvec r = { a.x + b.x, a.y + b.y, a.z + b.z }; return r; }
static dvec dscale(dvec a, double s) { dvec r = { a.x * s, a.y * s, a.z * s }; return r; }
static double ddot(dvec a, dvec b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static dvec dcross(dvec a, dvec b)
{
    dvec r = { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
    return r;
}
static double dlen(dvec a) { return sqrt(ddot(a, a)); }

/* ---- exact orientation test ----------------------------------------------
 *
 * A fast floating-point filter (Shewchuk, "Adaptive Precision
 * Floating-Point Arithmetic and Fast Robust Geometric Predicates", 1997)
 * answers almost every call. When it cannot be sure, i.e. for (nearly)
 * coplanar points, or when the double computation could overflow or
 * underflow, the determinant is evaluated exactly in integers: every
 * finite double is an integer times a power of two, so after shifting all
 * twelve coordinates to a common lowest exponent the determinant is an
 * integer polynomial. This is exact for every finite input, whatever its
 * scale or dynamic range. The integers are only as wide as the spread of
 * exponents among the four points needs: two or three 32-bit limbs for
 * typical input. Relies on IEEE double arithmetic without extended
 * precision or contraction (the default for C17 on the supported
 * compilers). */

/* Signed magnitude integer, little-endian 32-bit limbs. Capacity covers
 * the worst case: a coordinate spans at most 53 + 2098 bits (DBL_MAX down
 * to the smallest subnormal), a difference one more, the product of three
 * differences three times that, and the sum of six such products 3 more:
 * 6462 bits, 202 limbs. */
#define BIG_LIMBS 204

typedef struct {
    int      n;   /* limbs in use; 0 means zero */
    bool     neg;
    uint32_t d[BIG_LIMBS];
} big;

static void big_trim(big *r)
{
    while (r->n > 0 && r->d[r->n - 1] == 0)
        r->n--;
    if (r->n == 0)
        r->neg = false;
}

/* r = mag * 2^shift, negated if neg. mag < 2^53. */
static void big_from_shifted(big *r, uint64_t mag, bool neg, int shift)
{
    int limb = shift / 32, bit = shift % 32;
    assert(limb + 3 <= BIG_LIMBS);
    memset(r->d, 0, (size_t)(limb + 3) * sizeof r->d[0]);
    /* mag << bit fits in 85 bits: three limbs. */
    r->d[limb] = (uint32_t)(mag << bit);
    r->d[limb + 1] = (uint32_t)((mag << bit) >> 32);
    r->d[limb + 2] = bit ? (uint32_t)(mag >> (64 - bit)) : 0;
    r->n = limb + 3;
    r->neg = neg;
    big_trim(r);
}

static int big_cmp_mag(const big *a, const big *b)
{
    if (a->n != b->n)
        return a->n < b->n ? -1 : 1;
    for (int i = a->n - 1; i >= 0; i--)
        if (a->d[i] != b->d[i])
            return a->d[i] < b->d[i] ? -1 : 1;
    return 0;
}

/* r = a + b, or a - b if sub. r may alias neither a nor b. */
static void big_add(big *r, const big *a, const big *b, bool sub)
{
    bool bneg = b->neg != sub;
    if (a->neg == bneg) { /* same sign: add magnitudes */
        int n = a->n > b->n ? a->n : b->n;
        uint64_t carry = 0;
        for (int i = 0; i < n; i++) {
            uint64_t s = carry + (i < a->n ? a->d[i] : 0) + (i < b->n ? b->d[i] : 0);
            r->d[i] = (uint32_t)s;
            carry = s >> 32;
        }
        assert(n < BIG_LIMBS || carry == 0);
        if (carry)
            r->d[n++] = (uint32_t)carry;
        r->n = n;
        r->neg = a->neg;
    } else { /* opposite signs: subtract the smaller magnitude */
        const big *x = a, *y = b;
        bool neg = a->neg;
        if (big_cmp_mag(a, b) < 0) {
            x = b;
            y = a;
            neg = bneg;
        }
        int64_t borrow = 0;
        for (int i = 0; i < x->n; i++) {
            int64_t s = (int64_t)x->d[i] - (i < y->n ? y->d[i] : 0) - borrow;
            borrow = s < 0;
            r->d[i] = (uint32_t)(s + (borrow << 32));
        }
        r->n = x->n;
        r->neg = neg;
    }
    big_trim(r);
}

/* r = a * b. r may alias neither a nor b. */
static void big_mul(big *r, const big *a, const big *b)
{
    if (a->n == 0 || b->n == 0) {
        r->n = 0;
        r->neg = false;
        return;
    }
    int n = a->n + b->n;
    assert(n <= BIG_LIMBS);
    memset(r->d, 0, (size_t)n * sizeof r->d[0]);
    for (int i = 0; i < a->n; i++) {
        uint64_t carry = 0;
        for (int j = 0; j < b->n; j++) {
            uint64_t t = (uint64_t)a->d[i] * b->d[j] + r->d[i + j] + carry;
            r->d[i + j] = (uint32_t)t;
            carry = t >> 32;
        }
        r->d[i + b->n] = (uint32_t)carry;
    }
    r->n = n;
    r->neg = a->neg != b->neg;
    big_trim(r);
}

/* Exact sign of the orient3d determinant (as in the filter of orient()),
 * for any finite coordinates. */
static int orient_exact(const double c[12])
{
    /* c = a.xyz, b.xyz, cc.xyz, p.xyz. Write each as mag * 2^exp with an
     * integer mag < 2^53, then shift all to the lowest exp. */
    uint64_t mag[12];
    int ex[12], emin = INT_MAX;
    for (int i = 0; i < 12; i++) {
        mag[i] = 0;
        ex[i] = 0;
        if (c[i] == 0)
            continue;
        int e;
        double m = frexp(fabs(c[i]), &e); /* m in [0.5, 1) */
        mag[i] = (uint64_t)ldexp(m, 53);  /* exact: m has <= 53 bits */
        ex[i] = e - 53;
        while (!(mag[i] & 1)) { /* keep shifts small for typical input */
            mag[i] >>= 1;
            ex[i]++;
        }
        if (ex[i] < emin)
            emin = ex[i];
    }
    if (emin == INT_MAX)
        return 0; /* all four points are the origin */

    /* Differences from p: ad = a - p, bd = b - p, cd = cc - p. s[] is
     * scratch, here and below. */
    big d[9], s[5];
    for (int i = 0; i < 9; i++) {
        int j = 9 + i % 3;
        big_from_shifted(&s[0], mag[i], c[i] < 0, c[i] == 0 ? 0 : ex[i] - emin);
        big_from_shifted(&s[1], mag[j], c[j] < 0, c[j] == 0 ? 0 : ex[j] - emin);
        big_add(&d[i], &s[0], &s[1], true);
    }
    const big *adx = &d[0], *ady = &d[1], *adz = &d[2];
    const big *bdx = &d[3], *bdy = &d[4], *bdz = &d[5];
    const big *cdx = &d[6], *cdy = &d[7], *cdz = &d[8];

    /* det = adz (bdx cdy - cdx bdy) + bdz (cdx ady - adx cdy)
     *     + cdz (adx bdy - bdx ady). */
    big *t1 = &s[0], *t2 = &s[1], *t3 = &s[2], *acc = &s[3], *sum = &s[4];
    acc->n = 0;
    acc->neg = false;
    const big *terms[3][5] = { { adz, bdx, cdy, cdx, bdy },
                               { bdz, cdx, ady, adx, cdy },
                               { cdz, adx, bdy, bdx, ady } };
    for (int k = 0; k < 3; k++) {
        big_mul(t1, terms[k][1], terms[k][2]);
        big_mul(t2, terms[k][3], terms[k][4]);
        big_add(t3, t1, t2, true);
        big_mul(t1, terms[k][0], t3);
        big_add(sum, acc, t1, false);
        big *swap = acc; acc = sum; sum = swap;
    }
    return acc->n == 0 ? 0 : (acc->neg ? -1 : 1);
}

/* Sign of dot(cross(b - a, c - a), p - a): +1 if p is in front of the
 * triangle (a, b, c) seen counter-clockwise, -1 if behind, 0 if coplanar.
 * Exact for any finite input. */
static int orient(dvec a, dvec b, dvec c, dvec p)
{
    /* Shewchuk's orient3d with d = p, negated. */
    double adx = a.x - p.x, ady = a.y - p.y, adz = a.z - p.z;
    double bdx = b.x - p.x, bdy = b.y - p.y, bdz = b.z - p.z;
    double cdx = c.x - p.x, cdy = c.y - p.y, cdz = c.z - p.z;
    double bc = bdx * cdy - cdx * bdy;
    double ca = cdx * ady - adx * cdy;
    double ab = adx * bdy - bdx * ady;
    double det = adz * bc + bdz * ca + cdz * ab;
    double perm = (fabs(bdx * cdy) + fabs(cdx * bdy)) * fabs(adz) +
                  (fabs(cdx * ady) + fabs(adx * cdy)) * fabs(bdz) +
                  (fabs(adx * bdy) + fabs(bdx * ady)) * fabs(cdz);
    /* Shewchuk's bound assumes no overflow (perm finite; a NaN det fails
     * the comparison) and no underflow. Underflow adds an absolute error
     * of a few times 2^-1074 at most, negligible next to the bound as long
     * as perm is not tiny. */
    const double e = DBL_EPSILON / 2;
    if (isfinite(perm) && perm >= 0x1p-900 && fabs(det) > (7 + 56 * e) * e * perm)
        return det < 0 ? 1 : -1;

    const double co[12] = { a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, p.x, p.y, p.z };
    return -orient_exact(co);
}

/* A triangle of the hull under construction. Edge i runs from v[i] to
 * v[(i + 1) % 3], and adj[i] is the face on the other side of it. */
typedef struct {
    uint32_t v[3];
    int32_t  adj[3];
    dvec     n;          /* unit outward normal */
    double   d;          /* plane: dot(n, p) == d */
    int32_t  outside;    /* first point of the outside set, or -1 */
    int32_t  furthest;   /* point of the outside set furthest away */
    double   furthest_d;
    uint32_t stamp;      /* visibility test of iteration `stamp` */
    bool     visible;    /* result of that test */
    bool     alive;
} hface;

typedef struct {
    lobj_ctx  *lobj;
    const lobj_vec3 *in; /* the original points, for the exact tests */
    dvec      *p;        /* approximate copy, scaled to about unit size */
    size_t     count;
    double     eps;      /* degeneracy tolerance for the first simplex */

    int32_t   *next;     /* outside-set links, per point */
    int32_t   *start;    /* new face by its horizon start vertex, or -1 */

    hface     *faces;
    size_t     nfaces, cap_faces;
    int32_t   *stack;    /* faces to visit */
    size_t     cap_stack;
    int32_t   *visible;  /* faces visible from the current point */
    size_t     nvisible, cap_visible;
    int32_t   *horizon;  /* pairs (face, edge) on the horizon */
    size_t     nhorizon, cap_horizon;
    int32_t   *created;  /* faces created in the current iteration */
    size_t     ncreated, cap_created;
} qh;

/* Approximate signed distance; used only to rank outside points. */
static double plane_dist(const hface *f, dvec p)
{
    return ddot(f->n, p) - f->d;
}

/* Exactly: is point i strictly in front of face f? */
static bool in_front(const qh *q, const hface *f, int32_t i)
{
    return orient(dv(q->in[f->v[0]]), dv(q->in[f->v[1]]), dv(q->in[f->v[2]]),
                  dv(q->in[i])) > 0;
}

/* v scaled by a power of two so its largest component is about 1 (exact
 * up to underflow); 0 stays 0. */
static dvec dunit_scale(dvec v)
{
    double m = fmax(fabs(v.x), fmax(fabs(v.y), fabs(v.z)));
    if (!(m > 0))
        return v;
    int e;
    frexp(m, &e);
    dvec r = { ldexp(v.x, -e), ldexp(v.y, -e), ldexp(v.z, -e) };
    return r;
}

/* Appends face (a, b, c) with its plane. Returns its index, or -1 if out
 * of memory. The triangle is never degenerate (the exact tests guarantee
 * it), but its approximate normal can be: very close points can be equal
 * in the scaled copy. The normal is then 0, which only means that face
 * ranks all its outside points as equally far. */
static int32_t add_face(qh *q, uint32_t a, uint32_t b, uint32_t c, lobj_result *err)
{
    if (!lobj__reserve(q->lobj, (void **)&q->faces, &q->cap_faces, q->nfaces + 1,
                       sizeof *q->faces) || q->nfaces >= INT32_MAX) {
        *err = LOBJ_ERR_OUT_OF_MEMORY;
        return -1;
    }
    /* Scaling the edges first keeps the cross product from underflowing. */
    dvec n = dunit_scale(dcross(dunit_scale(dsub(q->p[b], q->p[a])),
                                dunit_scale(dsub(q->p[c], q->p[a]))));
    double len = dlen(n);
    hface *f = &q->faces[q->nfaces];
    f->v[0] = a; f->v[1] = b; f->v[2] = c;
    f->adj[0] = f->adj[1] = f->adj[2] = -1;
    f->n = len > 0 ? dscale(n, 1 / len) : (dvec){ 0, 0, 0 };
    f->d = ddot(f->n, q->p[a]);
    f->outside = -1;
    f->furthest = -1;
    f->furthest_d = 0;
    f->stamp = 0;
    f->visible = false;
    f->alive = true;
    return (int32_t)q->nfaces++;
}

/* Adds point i to the outside set of the first face in faces[] that it is
 * strictly in front of. Points in front of none are inside the hull or on
 * its surface: dropped. */
static void assign_point(qh *q, int32_t i, const int32_t *faces, size_t nf)
{
    for (size_t k = 0; k < nf; k++) {
        hface *f = &q->faces[faces[k]];
        if (in_front(q, f, i)) {
            double dist = plane_dist(f, q->p[i]);
            q->next[i] = f->outside;
            f->outside = i;
            if (f->furthest < 0 || dist > f->furthest_d) {
                f->furthest = i;
                f->furthest_d = dist;
            }
            return;
        }
    }
}

/* Index of the edge of face f that runs from a to b, or -1. */
static int find_edge(const hface *f, uint32_t a, uint32_t b)
{
    for (int i = 0; i < 3; i++)
        if (f->v[i] == a && f->v[(i + 1) % 3] == b)
            return i;
    return -1;
}

/* Builds the starting tetrahedron from four extreme points. */
static lobj_result initial_simplex(qh *q)
{
    const dvec *p = q->p;
    size_t n = q->count;

    /* The pair of axis extremes that are furthest apart. */
    size_t ext[6] = { 0, 0, 0, 0, 0, 0 }; /* min x, max x, min y, ... */
    for (size_t i = 1; i < n; i++) {
        if (p[i].x < p[ext[0]].x) ext[0] = i;
        if (p[i].x > p[ext[1]].x) ext[1] = i;
        if (p[i].y < p[ext[2]].y) ext[2] = i;
        if (p[i].y > p[ext[3]].y) ext[3] = i;
        if (p[i].z < p[ext[4]].z) ext[4] = i;
        if (p[i].z > p[ext[5]].z) ext[5] = i;
    }
    size_t i0 = 0, i1 = 0;
    double best = -1;
    for (int a = 0; a < 6; a++)
        for (int b = a + 1; b < 6; b++) {
            double d = dlen(dsub(p[ext[a]], p[ext[b]]));
            if (d > best) { best = d; i0 = ext[a]; i1 = ext[b]; }
        }
    if (!(best > q->eps))
        return LOBJ_ERR_INVALID_ARG; /* all points coincide */

    /* Furthest from the line i0-i1. */
    dvec dir = dsub(p[i1], p[i0]);
    size_t i2 = 0;
    best = -1;
    for (size_t i = 0; i < n; i++) {
        double d = dlen(dcross(dsub(p[i], p[i0]), dir)) / dlen(dir);
        if (d > best) { best = d; i2 = i; }
    }
    if (!(best > q->eps))
        return LOBJ_ERR_INVALID_ARG; /* collinear */

    /* Furthest from the plane i0-i1-i2. */
    dvec nrm = dcross(dir, dsub(p[i2], p[i0]));
    nrm = dscale(nrm, 1 / dlen(nrm));
    size_t i3 = 0;
    best = -1;
    for (size_t i = 0; i < n; i++) {
        double d = fabs(ddot(nrm, dsub(p[i], p[i0])));
        if (d > best) { best = d; i3 = i; }
    }
    if (!(best > q->eps))
        return LOBJ_ERR_INVALID_ARG; /* coplanar */

    /* Orient so that i3 is behind face (i0, i1, i2), exactly: the faces
     * must be exactly non-degenerate for the exact tests that follow. */
    int o = orient(dv(q->in[i0]), dv(q->in[i1]), dv(q->in[i2]), dv(q->in[i3]));
    if (o == 0)
        return LOBJ_ERR_INVALID_ARG;
    if (o > 0) {
        size_t t = i1; i1 = i2; i2 = t;
    }
    uint32_t a = (uint32_t)i0, b = (uint32_t)i1, c = (uint32_t)i2, d = (uint32_t)i3;
    const uint32_t tris[4][3] = { { a, b, c }, { a, d, b }, { b, d, c }, { c, d, a } };
    lobj_result err = LOBJ_OK;
    for (int f = 0; f < 4; f++)
        if (add_face(q, tris[f][0], tris[f][1], tris[f][2], &err) < 0)
            return err;

    /* Link the four faces: edge a->b of one face meets b->a of another. */
    for (int f = 0; f < 4; f++)
        for (int e = 0; e < 3; e++) {
            uint32_t va = q->faces[f].v[e], vb = q->faces[f].v[(e + 1) % 3];
            for (int g = 0; g < 4; g++)
                if (g != f && find_edge(&q->faces[g], vb, va) >= 0)
                    q->faces[f].adj[e] = g;
        }

    /* Every other point goes to the outside set of a face it can see. */
    const int32_t all[4] = { 0, 1, 2, 3 };
    for (size_t i = 0; i < n; i++)
        if (i != i0 && i != i1 && i != i2 && i != i3)
            assign_point(q, (int32_t)i, all, 4);
    return LOBJ_OK;
}

/* Adds the furthest outside point of face fi to the hull. */
static lobj_result add_point(qh *q, int32_t fi, uint32_t stamp)
{
    int32_t pi = q->faces[fi].furthest;

    /* Depth-first search for the faces p can see; the edges between a
     * visible and a hidden face form the horizon. */
    q->nvisible = q->nhorizon = 0;
    size_t nstack = 0;
    if (!lobj__reserve(q->lobj, (void **)&q->stack, &q->cap_stack, 1, sizeof *q->stack))
        return LOBJ_ERR_OUT_OF_MEMORY;
    q->faces[fi].stamp = stamp;
    q->faces[fi].visible = true;
    q->stack[nstack++] = fi;
    while (nstack > 0) {
        int32_t f = q->stack[--nstack];
        if (!lobj__reserve(q->lobj, (void **)&q->visible, &q->cap_visible,
                           q->nvisible + 1, sizeof *q->visible))
            return LOBJ_ERR_OUT_OF_MEMORY;
        q->visible[q->nvisible++] = f;
        for (int e = 0; e < 3; e++) {
            int32_t g = q->faces[f].adj[e];
            hface *gf = &q->faces[g];
            if (gf->stamp != stamp) {
                gf->stamp = stamp;
                gf->visible = in_front(q, gf, pi);
                if (gf->visible) {
                    if (!lobj__reserve(q->lobj, (void **)&q->stack, &q->cap_stack,
                                       nstack + 1, sizeof *q->stack))
                        return LOBJ_ERR_OUT_OF_MEMORY;
                    q->stack[nstack++] = g;
                    continue;
                }
            }
            if (!gf->visible) {
                if (!lobj__reserve(q->lobj, (void **)&q->horizon, &q->cap_horizon,
                                   q->nhorizon + 2, sizeof *q->horizon))
                    return LOBJ_ERR_OUT_OF_MEMORY;
                q->horizon[q->nhorizon++] = f;
                q->horizon[q->nhorizon++] = e;
            }
        }
    }

    /* One new face from each horizon edge to p. A horizon edge a->b keeps
     * its direction, so the new face (a, b, p) faces outward. */
    q->ncreated = 0;
    lobj_result err = LOBJ_OK;
    for (size_t k = 0; k < q->nhorizon; k += 2) {
        int32_t f = q->horizon[k], e = q->horizon[k + 1];
        uint32_t a = q->faces[f].v[e], b = q->faces[f].v[(e + 1) % 3];
        int32_t g = q->faces[f].adj[e];
        int32_t nf = add_face(q, a, b, (uint32_t)pi, &err);
        if (nf < 0)
            return err;
        if (!lobj__reserve(q->lobj, (void **)&q->created, &q->cap_created,
                           q->ncreated + 1, sizeof *q->created))
            return LOBJ_ERR_OUT_OF_MEMORY;
        q->created[q->ncreated++] = nf;

        /* Across a->b: the hidden face, whose edge b->a now borders nf. */
        q->faces[nf].adj[0] = g;
        int ge = find_edge(&q->faces[g], b, a);
        if (ge < 0 || q->start[a] >= 0)
            return LOBJ_ERR_INVALID_ARG; /* horizon is not a simple loop */
        q->faces[g].adj[ge] = nf;
        q->start[a] = nf;
    }
    /* Across b->p: the new face whose horizon edge starts at b. */
    for (size_t k = 0; k < q->ncreated; k++) {
        hface *f = &q->faces[q->created[k]];
        int32_t m = q->start[f->v[1]];
        if (m < 0)
            return LOBJ_ERR_INVALID_ARG;
        f->adj[1] = m;
        q->faces[m].adj[2] = q->created[k];
    }
    for (size_t k = 0; k < q->ncreated; k++)
        q->start[q->faces[q->created[k]].v[0]] = -1;

    /* The visible faces are now inside: hand their outside points to the
     * new faces, and drop them. */
    for (size_t k = 0; k < q->nvisible; k++) {
        hface *f = &q->faces[q->visible[k]];
        f->alive = false;
        for (int32_t i = f->outside; i >= 0;) {
            int32_t nx = q->next[i];
            if (i != pi)
                assign_point(q, i, q->created, q->ncreated);
            i = nx;
        }
        f->outside = -1;
    }
    return LOBJ_OK;
}

static void qh_free(qh *q)
{
    lobj__free(q->lobj, q->p);
    lobj__free(q->lobj, q->next);
    lobj__free(q->lobj, q->start);
    lobj__free(q->lobj, q->faces);
    lobj__free(q->lobj, q->stack);
    lobj__free(q->lobj, q->visible);
    lobj__free(q->lobj, q->horizon);
    lobj__free(q->lobj, q->created);
}

/* Volume, centroid and inertia (density 1) of the closed triangle surface,
 * from the tetrahedra between a reference point and each triangle. Each
 * tetrahedron with edge vectors a, b, c (from the reference point) adds
 * det/120 (aa^T + bb^T + cc^T + ss^T), s = a + b + c, to the second moment
 * C; then I = trace(C) Id - C, shifted to the centroid. */
static void hull_mass(lobj_convex_hull *h)
{
    dvec ref = { 0, 0, 0 };
    for (size_t i = 0; i < h->vertex_count; i++)
        ref = dadd(ref, dv(h->vertices[i]));
    ref = dscale(ref, 1.0 / (double)h->vertex_count);

    double vol = 0, c[3][3] = { { 0 } };
    dvec first = { 0, 0, 0 };
    for (size_t t = 0; t < h->triangle_count; t++) {
        dvec a = dsub(dv(h->vertices[h->indices[3 * t + 0]]), ref);
        dvec b = dsub(dv(h->vertices[h->indices[3 * t + 1]]), ref);
        dvec cc = dsub(dv(h->vertices[h->indices[3 * t + 2]]), ref);
        double det = ddot(a, dcross(b, cc));
        dvec s = dadd(dadd(a, b), cc);
        vol += det / 6;
        first = dadd(first, dscale(s, det / 24));
        const double va[3] = { a.x, a.y, a.z }, vb[3] = { b.x, b.y, b.z },
                     vc[3] = { cc.x, cc.y, cc.z }, vs[3] = { s.x, s.y, s.z };
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                c[i][j] += det / 120 *
                           (va[i] * va[j] + vb[i] * vb[j] + vc[i] * vc[j] + vs[i] * vs[j]);
    }

    dvec com = vol > 0 ? dscale(first, 1 / vol) : first;
    const double m[3] = { com.x, com.y, com.z };
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            c[i][j] -= vol * m[i] * m[j]; /* parallel axis, to the centroid */
    double tr = c[0][0] + c[1][1] + c[2][2];

    lobj_mat3 inertia;
    for (int j = 0; j < 3; j++) {
        double col[3];
        for (int i = 0; i < 3; i++)
            col[i] = (i == j ? tr : 0) - c[i][j];
        inertia.c[j] = lobj_vec3_make(lobj__real_from_double(col[0]),
                                      lobj__real_from_double(col[1]),
                                      lobj__real_from_double(col[2]));
    }
    /* A huge hull can exceed float range: store infinity, which the mass
     * check then rejects, instead of an undefined cast. */
    h->volume = lobj__real_from_double(vol);
    h->centroid = lobj_vec3_make(lobj__real_from_double(ref.x + com.x),
                                 lobj__real_from_double(ref.y + com.y),
                                 lobj__real_from_double(ref.z + com.z));
    h->unit_inertia = inertia;
}

/* Packs the live faces into a new hull. */
static lobj_result build_hull(qh *q, lobj_convex_hull **out)
{
    /* Reuse `start` to map input points to hull vertex indices. */
    int32_t *map = q->start;
    size_t nv = 0, nt = 0;
    for (size_t f = 0; f < q->nfaces; f++) {
        if (!q->faces[f].alive)
            continue;
        nt++;
        for (int k = 0; k < 3; k++) {
            uint32_t v = q->faces[f].v[k];
            if (map[v] < 0)
                map[v] = (int32_t)nv++;
        }
    }

    size_t size = sizeof(lobj_convex_hull) + nv * sizeof(lobj_vec3) +
                  3 * nt * sizeof(uint32_t);
    lobj_convex_hull *h = lobj__alloc(q->lobj, size);
    if (!h)
        return LOBJ_ERR_OUT_OF_MEMORY;
    h->vertex_count = nv;
    h->triangle_count = nt;
    h->vertices = (lobj_vec3 *)(h + 1);
    h->indices = (uint32_t *)(h->vertices + nv);

    for (size_t i = 0; i < q->count; i++)
        if (map[i] >= 0)
            h->vertices[map[i]] = q->in[i];
    size_t t = 0;
    for (size_t f = 0; f < q->nfaces; f++) {
        if (!q->faces[f].alive)
            continue;
        for (int k = 0; k < 3; k++)
            h->indices[3 * t + k] = (uint32_t)map[q->faces[f].v[k]];
        t++;
    }
    h->aabb = lobj_aabb_from_points(h->vertices, nv);
    hull_mass(h);
    lobj__object_init(&h->base, q->lobj);
    *out = h;
    return LOBJ_OK;
}

static lobj_result quickhull(lobj_ctx *lobj, const lobj_vec3 *points, size_t count,
                             lobj_convex_hull **out)
{
    qh q;
    memset(&q, 0, sizeof q);
    q.lobj = lobj;
    q.in = points;
    q.count = count;

    lobj_result err = LOBJ_ERR_OUT_OF_MEMORY;
    q.p = lobj__alloc_array(lobj, count, sizeof *q.p);
    q.next = lobj__alloc_array(lobj, count, sizeof *q.next);
    q.start = lobj__alloc_array(lobj, count, sizeof *q.start);
    if (!q.p || !q.next || !q.start)
        goto done;

    /* The approximate copy: the points scaled by a power of two so the
     * largest coordinate is in [0.5, 1), which keeps lengths and cross
     * products in range at any input scale. ldexp() per coordinate, since
     * the factor itself can overflow (2^1074 for subnormal input). With a
     * huge spread of magnitudes, small coordinates lose bits here; that
     * only affects the approximate work, not the exact tests. */
    double mx = 0, my = 0, mz = 0;
    for (size_t i = 0; i < count; i++) {
        mx = fmax(mx, fabs((double)points[i].x));
        my = fmax(my, fabs((double)points[i].y));
        mz = fmax(mz, fabs((double)points[i].z));
    }
    double m = fmax(mx, fmax(my, mz));
    if (!(m > 0)) {
        err = LOBJ_ERR_INVALID_ARG; /* every point is the origin */
        goto done;
    }
    int e;
    frexp(m, &e);
    for (size_t i = 0; i < count; i++) {
        dvec v = dv(points[i]);
        q.p[i] = (dvec){ ldexp(v.x, -e), ldexp(v.y, -e), ldexp(v.z, -e) };
        q.next[i] = -1;
        q.start[i] = -1;
    }
    /* Tolerance for rejecting nearly degenerate input in initial_simplex: a
     * few units of rounding in `real` at the (scaled) size of the input. */
    double real_eps = sizeof(real) == sizeof(float) ? FLT_EPSILON : DBL_EPSILON;
    q.eps = 4 * real_eps * (ldexp(mx, -e) + ldexp(my, -e) + ldexp(mz, -e));

    err = initial_simplex(&q);
    if (err != LOBJ_OK)
        goto done;

    /* New faces are appended, so one pass over the growing array visits
     * every face that ever has an outside set. */
    uint32_t stamp = 0;
    for (size_t f = 0; f < q.nfaces; f++) {
        if (!q.faces[f].alive || q.faces[f].outside < 0)
            continue;
        err = add_point(&q, (int32_t)f, ++stamp);
        if (err != LOBJ_OK)
            goto done;
    }

    err = build_hull(&q, out);

done:
    qh_free(&q);
    return err;
}

/* ---- public API --------------------------------------------------------- */

void lobj_convex_hull_create(lobj_ctx *lobj, const lobj_vec3 *points,
                             size_t count, lobj_shape *out, lobj_result *err)
{
    assert(lobj != NULL && out != NULL && err != NULL);
    *out = lobj_shape_none();
    if (count < 4 || count > INT32_MAX || !points) {
        *err = LOBJ_ERR_INVALID_ARG;
        return;
    }
    for (size_t i = 0; i < count; i++)
        if (!lobj_vec3_is_finite(points[i])) {
            *err = LOBJ_ERR_INVALID_ARG;
            return;
        }

    lobj_convex_hull *h = NULL;
    *err = quickhull(lobj, points, count, &h);
    if (*err != LOBJ_OK)
        return;
    out->type = LOBJ_SHAPE_CONVEX_HULL;
    out->hull = h;
}

void lobj__hull_destroy(lobj_convex_hull *h)
{
    lobj_ctx *lobj = h->base.lobj;
    lobj__object_destroyed(lobj);
    lobj__free(lobj, h); /* one block: vertices and indices included */
}

size_t lobj_convex_hull_vertex_count(const lobj_convex_hull *h) { return h->vertex_count; }
const lobj_vec3 *lobj_convex_hull_vertices(const lobj_convex_hull *h) { return h->vertices; }
size_t lobj_convex_hull_triangle_count(const lobj_convex_hull *h) { return h->triangle_count; }
const uint32_t *lobj_convex_hull_indices(const lobj_convex_hull *h) { return h->indices; }
