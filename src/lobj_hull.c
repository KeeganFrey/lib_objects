/* Convex hull construction (Quickhull) and its mass properties
 * (design note §8, §9.2).
 *
 * Whether a point is in front of a face is decided with an exact
 * orientation test (below), not a distance tolerance. A tolerance lets
 * nearly coplanar faces meet at slightly reflex edges, and on large flat
 * regions those can turn a later triangle inside out; with exact signs the
 * hull under construction is always exactly convex, so that cannot happen.
 * Distances in double are still used to pick the furthest point, which
 * only affects the order of work, and a tolerance is used once, to reject
 * input that is nearly coincident, collinear or coplanar. The stored
 * vertices are the original input points. */
#include "lobj_internal.h"

#include <assert.h>
#include <float.h>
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
 * Expansion arithmetic after Shewchuk, "Adaptive Precision Floating-Point
 * Arithmetic and Fast Robust Geometric Predicates" (1997): a number is held
 * exactly as a sum of doubles of increasing magnitude that do not overlap,
 * and its sign is the sign of the largest one. A fast floating-point
 * filter answers almost every call; the exact path runs only when the
 * filter cannot be sure, i.e. for (nearly) coplanar points. Relies on IEEE
 * double arithmetic without extended precision or contraction (the
 * default for C17 on the supported compilers) and on a correctly rounded
 * fma(), which C99 requires. */

static void two_sum(double a, double b, double *x, double *y)
{
    *x = a + b;
    double bv = *x - a, av = *x - bv;
    *y = (a - av) + (b - bv);
}

static void fast_two_sum(double a, double b, double *x, double *y) /* |a| >= |b| */
{
    *x = a + b;
    *y = b - (*x - a);
}

static void two_diff(double a, double b, double *x, double *y)
{
    *x = a - b;
    double bv = a - *x, av = *x + bv;
    *y = (a - av) + (bv - b);
}

static void two_product(double a, double b, double *x, double *y)
{
    *x = a * b;
    *y = fma(a, b, -*x);
}

/* h = e + b. h has room for n + 1 terms. Returns the length of h. */
static int grow_expansion(const double *e, int n, double b, double *h)
{
    double q = b, hh;
    int hn = 0;
    for (int i = 0; i < n; i++) {
        two_sum(q, e[i], &q, &hh);
        if (hh != 0)
            h[hn++] = hh;
    }
    if (q != 0 || hn == 0)
        h[hn++] = q;
    return hn;
}

/* h = e + f, using tmp (room for ne + nf terms) as scratch. */
static int expansion_sum(const double *e, int ne, const double *f, int nf, double *h,
                         double *tmp)
{
    int n = ne;
    for (int i = 0; i < ne; i++)
        h[i] = e[i];
    for (int j = 0; j < nf; j++) {
        n = grow_expansion(h, n, f[j], tmp);
        for (int i = 0; i < n; i++)
            h[i] = tmp[i];
    }
    return n;
}

/* h = e * b. h has room for 2n terms. */
static int scale_expansion(const double *e, int n, double b, double *h)
{
    double q, hh, t1, t0, sum;
    int hn = 0;
    two_product(e[0], b, &q, &hh);
    if (hh != 0)
        h[hn++] = hh;
    for (int i = 1; i < n; i++) {
        two_product(e[i], b, &t1, &t0);
        two_sum(q, t0, &sum, &hh);
        if (hh != 0)
            h[hn++] = hh;
        fast_two_sum(t1, sum, &q, &hh);
        if (hh != 0)
            h[hn++] = hh;
    }
    if (q != 0 || hn == 0)
        h[hn++] = q;
    return hn;
}

/* h = e * f. h has room for 2 ne nf terms. */
static int expansion_product(const double *e, int ne, const double *f, int nf, double *h)
{
    double part[64], sum[256], tmp[256];
    int n = 0;
    for (int j = 0; j < nf; j++) {
        int np = scale_expansion(e, ne, f[j], part);
        n = expansion_sum(h, n, part, np, sum, tmp);
        for (int i = 0; i < n; i++)
            h[i] = sum[i];
    }
    return n;
}

static int expansion_sign(const double *e, int n)
{
    return e[n - 1] > 0 ? 1 : (e[n - 1] < 0 ? -1 : 0);
}

/* (x1 y2 - x2 y1) exactly, for 2-term expansions. Result: up to 16 terms. */
static int cross_term(const double *x1, const double *y2, const double *x2,
                      const double *y1, double *h)
{
    double p[8], m[8], tmp[16];
    int np = expansion_product(x1, 2, y2, 2, p);
    int nm = expansion_product(x2, 2, y1, 2, m);
    for (int i = 0; i < nm; i++)
        m[i] = -m[i];
    return expansion_sum(p, np, m, nm, h, tmp);
}

/* Sign of dot(cross(b - a, c - a), p - a): +1 if p is in front of the
 * triangle (a, b, c) seen counter-clockwise, -1 if behind, 0 if coplanar.
 * Exact for any finite input whose products do not overflow. */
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
    const double e = DBL_EPSILON / 2;
    if (fabs(det) > (7 + 56 * e) * e * perm)
        return det < 0 ? 1 : -1;

    /* Exact: each difference is a 2-term expansion. */
    double d[9][2];
    two_diff(a.x, p.x, &d[0][1], &d[0][0]);
    two_diff(a.y, p.y, &d[1][1], &d[1][0]);
    two_diff(a.z, p.z, &d[2][1], &d[2][0]);
    two_diff(b.x, p.x, &d[3][1], &d[3][0]);
    two_diff(b.y, p.y, &d[4][1], &d[4][0]);
    two_diff(b.z, p.z, &d[5][1], &d[5][0]);
    two_diff(c.x, p.x, &d[6][1], &d[6][0]);
    two_diff(c.y, p.y, &d[7][1], &d[7][0]);
    two_diff(c.z, p.z, &d[8][1], &d[8][0]);
    const double *ax = d[0], *ay = d[1], *az = d[2], *bx = d[3], *by = d[4],
                 *bz = d[5], *cx = d[6], *cy = d[7], *cz = d[8];

    double t[16], s1[64], s2[64], s3[64], u[128], w[192], tmp[192];
    int nt = cross_term(bx, cy, cx, by, t);
    int n1 = expansion_product(t, nt, az, 2, s1);
    nt = cross_term(cx, ay, ax, cy, t);
    int n2 = expansion_product(t, nt, bz, 2, s2);
    nt = cross_term(ax, by, bx, ay, t);
    int n3 = expansion_product(t, nt, cz, 2, s3);
    int nu = expansion_sum(s1, n1, s2, n2, u, tmp);
    int nw = expansion_sum(u, nu, s3, n3, w, tmp);
    return -expansion_sign(w, nw);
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
    const lobj_vec3 *in;
    dvec      *p;        /* count points in double */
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
static bool in_front(const qh *q, const hface *f, dvec p)
{
    return orient(q->p[f->v[0]], q->p[f->v[1]], q->p[f->v[2]], p) > 0;
}

/* Appends face (a, b, c) with its plane. Returns its index, -1 if out of
 * memory, or -2 if the triangle is degenerate. */
static int32_t add_face(qh *q, uint32_t a, uint32_t b, uint32_t c, lobj_result *err)
{
    if (!lobj__reserve(q->lobj, (void **)&q->faces, &q->cap_faces, q->nfaces + 1,
                       sizeof *q->faces) || q->nfaces >= INT32_MAX) {
        *err = LOBJ_ERR_OUT_OF_MEMORY;
        return -1;
    }
    dvec n = dcross(dsub(q->p[b], q->p[a]), dsub(q->p[c], q->p[a]));
    double len = dlen(n);
    if (!(len > 0)) {
        *err = LOBJ_ERR_INVALID_ARG;
        return -2;
    }
    hface *f = &q->faces[q->nfaces];
    f->v[0] = a; f->v[1] = b; f->v[2] = c;
    f->adj[0] = f->adj[1] = f->adj[2] = -1;
    f->n = dscale(n, 1 / len);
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
        if (in_front(q, f, q->p[i])) {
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
    double best_signed = 0;
    best = -1;
    for (size_t i = 0; i < n; i++) {
        double d = ddot(nrm, dsub(p[i], p[i0]));
        if (fabs(d) > best) { best = fabs(d); best_signed = d; i3 = i; }
    }
    if (!(best > q->eps))
        return LOBJ_ERR_INVALID_ARG; /* coplanar */

    /* Orient so that i3 is behind face (i0, i1, i2). */
    if (best_signed > 0) {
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
    dvec p = q->p[pi];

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
                gf->visible = in_front(q, gf, p);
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

    /* Work on the points scaled by a power of two so the largest coordinate
     * is in [0.5, 1). That is exact, so it changes no orientation, and it
     * keeps squared lengths and the triple products of the orientation
     * test in range at any input scale (with `real` = double, 1e100 to the
     * fourth power would overflow). The stored vertices are the originals. */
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
    double inv = ldexp(1.0, -e);
    for (size_t i = 0; i < count; i++) {
        q.p[i] = dscale(dv(points[i]), inv);
        q.next[i] = -1;
        q.start[i] = -1;
    }
    /* Tolerance for rejecting nearly degenerate input in initial_simplex: a
     * few units of rounding in `real` at the (scaled) size of the input. */
    double real_eps = sizeof(real) == sizeof(float) ? FLT_EPSILON : DBL_EPSILON;
    q.eps = 4 * real_eps * (mx + my + mz) * inv;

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
