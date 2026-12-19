/* Tests for OBJ loading (design note §6.1, phase 3): the statements and
 * index forms that are read, texture coordinates and normals, those that
 * are ignored, malformed input, file I/O and out-of-memory handling. */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L /* getcwd */
#endif

#include "lib_objects/lobj_obj.h"
#include "lib_objects/lobj_shape.h"
#include "test_alloc.h"
#include "test_check.h"
#include "test_util.h"

#include <stdio.h>
#include <string.h>

#ifdef _WIN32
#include <direct.h>
#define test_getcwd _getcwd
#else
#include <unistd.h>
#define test_getcwd getcwd
#endif

static lobj_ctx *ctx(void)
{
    lobj_result err;
    return lobj_init(NULL, &err);
}

/* Parses text; on success checks the vertex and triangle counts, then
 * releases the mesh. Returns the result code. */
static lobj_result parse_counts(const char *text, size_t nv, size_t nt)
{
    lobj_ctx *lobj = ctx();
    lobj_shape s = lobj_shape_sphere(1);
    lobj_result err = ERR_GARBAGE;
    lobj_mesh_parse_obj(lobj, text, strlen(text), &s, &err);
    if (err == LOBJ_OK) {
        CHECK(s.type == LOBJ_SHAPE_MESH);
        CHECK(lobj_mesh_vertex_count(s.mesh) == nv);
        CHECK(lobj_mesh_triangle_count(s.mesh) == nt);
        lobj_result e2;
        lobj_shape_unref(lobj, &s, &e2);
    } else {
        CHECK(s.type == LOBJ_SHAPE_NONE);
    }
    lobj_shutdown(lobj);
    return err;
}

static const char cube_obj[] =
    "# A unit cube with quad faces\n"
    "mtllib cube.mtl\n"
    "o Cube\n"
    "v -0.5 -0.5 -0.5\n"
    "v  0.5 -0.5 -0.5\n"
    "v  0.5  0.5 -0.5\n"
    "v -0.5  0.5 -0.5\n"
    "v -0.5 -0.5  0.5\n"
    "v  0.5 -0.5  0.5\n"
    "v  0.5  0.5  0.5\n"
    "v -0.5  0.5  0.5\n"
    "vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\n"
    "vn 0 0 -1\n"
    "usemtl Material\n"
    "s off\n"
    "g sides\n"
    "f 1/1/1 4/4/1 3/3/1 2/2/1\n"   /* i/t/n */
    "f 5/1 6/2 7/3 8/4\n"           /* i/t */
    "f 1//1 2//1 6//1 5//1\n"       /* i//n */
    "f 4 8 7 3\n"                   /* i */
    "f -8 -4 -1 -5\n"               /* negative: 1 5 8 4 */
    "f 2 3 7 6\n";

static void cube_file(void)
{
    lobj_ctx *lobj = ctx();
    lobj_shape s;
    lobj_result err = ERR_GARBAGE;
    lobj_mesh_parse_obj(lobj, cube_obj, sizeof cube_obj - 1, &s, &err);
    CHECK(err == LOBJ_OK && s.type == LOBJ_SHAPE_MESH);
    if (err != LOBJ_OK)
        return;
    CHECK(lobj_mesh_vertex_count(s.mesh) == 8);
    CHECK(lobj_mesh_triangle_count(s.mesh) == 12);
    CHECK(VNEAR(lobj_mesh_vertices(s.mesh)[6], V3(0.5, 0.5, 0.5)));
    CHECK(aabb_near(lobj_shape_local_aabb(&s), V3(-0.5, -0.5, -0.5), V3(0.5, 0.5, 0.5)));

    const uint32_t *idx = lobj_mesh_indices(s.mesh);
    /* First quad 1 4 3 2 -> fan (0 3 2), (0 2 1). */
    CHECK(idx[0] == 0 && idx[1] == 3 && idx[2] == 2);
    CHECK(idx[3] == 0 && idx[4] == 2 && idx[5] == 1);
    /* Negative face -8 -4 -1 -5 with 8 vertices -> 0 4 7 3. */
    CHECK(idx[24] == 0 && idx[25] == 4 && idx[26] == 7);
    CHECK(idx[27] == 0 && idx[28] == 7 && idx[29] == 3);

    /* UVs and normals are kept, indexed per corner. */
    CHECK(lobj_mesh_uv_count(s.mesh) == 4 && lobj_mesh_normal_count(s.mesh) == 1);
    const lobj_vec2 *uv = lobj_mesh_uvs(s.mesh);
    const uint32_t *ti = lobj_mesh_uv_indices(s.mesh);
    const uint32_t *ni = lobj_mesh_normal_indices(s.mesh);
    CHECK(uv != NULL && ti != NULL && ni != NULL);
    if (uv && ti && ni) {
        CHECK(lobj_vec2_approx_eq(uv[2], lobj_vec2_make(1, 1), EPS));
        CHECK(VNEAR(lobj_mesh_normals(s.mesh)[0], V3(0, 0, -1)));
        /* f 1/1/1 4/4/1 3/3/1 2/2/1 -> (0 3 2), (0 2 1) for both. */
        CHECK(ti[0] == 0 && ti[1] == 3 && ti[2] == 2);
        CHECK(ti[3] == 0 && ti[4] == 2 && ti[5] == 1);
        for (int k = 0; k < 6; k++)
            CHECK(ni[k] == 0);
        /* f 5/1 6/2 7/3 8/4: UVs but no normals. */
        CHECK(ti[6] == 0 && ti[7] == 1 && ti[8] == 2);
        CHECK(ni[6] == LOBJ_MESH_NO_INDEX && ni[11] == LOBJ_MESH_NO_INDEX);
        /* f 1//1 2//1 6//1 5//1: normals but no UVs. */
        CHECK(ti[12] == LOBJ_MESH_NO_INDEX && ni[12] == 0);
        /* f 4 8 7 3: neither. */
        CHECK(ti[18] == LOBJ_MESH_NO_INDEX && ni[18] == LOBJ_MESH_NO_INDEX);
    }

    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static void syntax_variants(void)
{
    /* CRLF, lone CR, tabs, trailing comments, no final newline. */
    CHECK(parse_counts("v 0 0 0\r\nv 1 0 0\r\nv 0 1 0\r\nf 1 2 3\r\n", 3, 1) == LOBJ_OK);
    CHECK(parse_counts("v 0 0 0\rv 1 0 0\rv 0 1 0\rf 1 2 3", 3, 1) == LOBJ_OK);
    CHECK(parse_counts("v\t0\t0\t0\nv 1 0 0 # x\nv 0 1 0\n  f 1 2 3  # tri", 3, 1) == LOBJ_OK);
    /* Extra components: w, or vertex colors. */
    CHECK(parse_counts("v 0 0 0 1\nv 1 0 0 1 0 0\nv 0 1 0\nf 1 2 3\n", 3, 1) == LOBJ_OK);
    /* Number forms. */
    CHECK(parse_counts("v +1 -2.5 .5\nv 1e2 -3E-1 0.\nv 0 1 0\nf 1 2 3\n", 3, 1) == LOBJ_OK);
    /* A pentagon becomes a fan of three triangles. */
    CHECK(parse_counts("v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0.5 2 0\nv 0 1 0\nf 1 2 3 4 5\n",
                       5, 3) == LOBJ_OK);
    /* A face may come before the vertices it uses (positive indices). */
    CHECK(parse_counts("f 1 2 3\nv 0 0 0\nv 1 0 0\nv 0 1 0\n", 3, 1) == LOBJ_OK);
    /* Negative texture / normal indices. */
    CHECK(parse_counts("v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nvt 1 0\nvn 0 0 1\n"
                       "f 1/-1/-1 2//-1 3/-2\n", 3, 1) == LOBJ_OK);
    /* Ignored statements, including lines and points. */
    CHECK(parse_counts("v 0 0 0\nv 1 0 0\nv 0 1 0\nl 1 2\np 1\nvp 0.5\n"
                       "cstype bezier\nf 1 2 3\n", 3, 1) == LOBJ_OK);
}

static void number_values(void)
{
    lobj_ctx *lobj = ctx();
    const char *text = "v 1.25 -0.0625 1e-3\nv 12345.5 -6.5e2 0.000001\nv 0 0 0\nf 1 2 3\n";
    lobj_shape s;
    lobj_result err;
    lobj_mesh_parse_obj(lobj, text, strlen(text), &s, &err);
    CHECK(err == LOBJ_OK);
    if (err == LOBJ_OK) {
        const lobj_vec3 *v = lobj_mesh_vertices(s.mesh);
        CHECK(v[0].x == (real)1.25 && v[0].y == (real)-0.0625 && NEAR(v[0].z, (real)1e-3));
        CHECK(v[1].x == (real)12345.5 && v[1].y == (real)-650);
        CHECK(lobj_real_approx_eq(v[1].z, (real)1e-6, (real)1e-9));
        lobj_shape_unref(lobj, &s, &err);
    }
    lobj_shutdown(lobj);
}

/* Parses text, which must succeed. The caller releases the mesh. */
static lobj_shape parse_ok(lobj_ctx *lobj, const char *text)
{
    lobj_shape s = lobj_shape_none();
    lobj_result err = ERR_GARBAGE;
    lobj_mesh_parse_obj(lobj, text, strlen(text), &s, &err);
    CHECK(err == LOBJ_OK && s.type == LOBJ_SHAPE_MESH);
    return s;
}

static void uvs_and_normals(void)
{
    lobj_ctx *lobj = ctx();
    lobj_result err;

    /* No vt or vn: the mesh has no UVs or normals. */
    lobj_shape s = parse_ok(lobj, "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
    if (s.type == LOBJ_SHAPE_MESH) {
        CHECK(lobj_mesh_uv_count(s.mesh) == 0 && lobj_mesh_uvs(s.mesh) == NULL &&
              lobj_mesh_uv_indices(s.mesh) == NULL);
        CHECK(lobj_mesh_normal_count(s.mesh) == 0 && lobj_mesh_normals(s.mesh) == NULL &&
              lobj_mesh_normal_indices(s.mesh) == NULL);
        lobj_shape_unref(lobj, &s, &err);
    }

    /* vt with only u (v defaults to 0) and with w (ignored); vn kept as
     * given, not normalized; unused vt / vn are kept; a face may come
     * before the vt / vn it uses. */
    s = parse_ok(lobj,
                 "f 1/3/2 2/1/2 3/2/2\n"
                 "v 0 0 0\nv 1 0 0\nv 0 1 0\n"
                 "vt 0.25\nvt 0.5 0.75 0.125\nvt 1 1\nvt 9 9\n"
                 "vn 1 0 0\nvn 0 0 3\n");
    if (s.type == LOBJ_SHAPE_MESH) {
        const lobj_vec2 *uv = lobj_mesh_uvs(s.mesh);
        CHECK(lobj_mesh_uv_count(s.mesh) == 4);
        CHECK(uv[0].x == (real)0.25 && uv[0].y == 0);
        CHECK(uv[1].x == (real)0.5 && uv[1].y == (real)0.75);
        CHECK(lobj_mesh_normal_count(s.mesh) == 2);
        CHECK(VNEAR(lobj_mesh_normals(s.mesh)[1], V3(0, 0, 3)));
        const uint32_t *ti = lobj_mesh_uv_indices(s.mesh);
        const uint32_t *ni = lobj_mesh_normal_indices(s.mesh);
        CHECK(ti[0] == 2 && ti[1] == 0 && ti[2] == 1);
        CHECK(ni[0] == 1 && ni[1] == 1 && ni[2] == 1);
        lobj_shape_unref(lobj, &s, &err);
    }

    /* A quad sharing positions with different UVs per face (a seam): the
     * positions are not duplicated, and the fan carries the UVs along. */
    s = parse_ok(lobj,
                 "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n"
                 "vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvt 0.5 0.5\n"
                 "f 1/1 2/2 3/3 4/4\n"
                 "f 1/5 3/5 2/5\n");
    if (s.type == LOBJ_SHAPE_MESH) {
        CHECK(lobj_mesh_vertex_count(s.mesh) == 4 && lobj_mesh_triangle_count(s.mesh) == 3);
        const uint32_t *idx = lobj_mesh_indices(s.mesh);
        const uint32_t *ti = lobj_mesh_uv_indices(s.mesh);
        /* (0 1 2), (0 2 3), then (0 2 1). */
        CHECK(idx[3] == 0 && idx[4] == 2 && idx[5] == 3);
        CHECK(ti[3] == 0 && ti[4] == 2 && ti[5] == 3);
        CHECK(idx[6] == 0 && ti[6] == 4 && ti[7] == 4 && ti[8] == 4);
        CHECK(lobj_mesh_normals(s.mesh) == NULL);
        lobj_shape_unref(lobj, &s, &err);
    }

    /* Negative indices are relative to the vt / vn read so far. */
    s = parse_ok(lobj,
                 "v 0 0 0\nv 1 0 0\nv 0 1 0\n"
                 "vt 0 0\nvn 1 0 0\n"
                 "f 1/-1/-1 2/-1/-1 3/-1/-1\n"
                 "vt 1 1\nvn 0 1 0\n"
                 "f 1/-1/-1 2/-2/-2 3/-1/-1\n");
    if (s.type == LOBJ_SHAPE_MESH) {
        const uint32_t *ti = lobj_mesh_uv_indices(s.mesh);
        const uint32_t *ni = lobj_mesh_normal_indices(s.mesh);
        CHECK(ti[0] == 0 && ti[2] == 0 && ni[1] == 0);
        CHECK(ti[3] == 1 && ti[4] == 0 && ti[5] == 1);
        CHECK(ni[3] == 1 && ni[4] == 0 && ni[5] == 1);
        lobj_shape_unref(lobj, &s, &err);
    }

    lobj_shutdown(lobj);
}

static void malformed(void)
{
    const char *bad[] = {
        "",                                          /* nothing */
        "# only a comment\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\n",               /* no faces */
        "v 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n",         /* short vertex */
        "v 0 0 x\nv 1 0 0\nv 0 1 0\nf 1 2 3\n",       /* not a number */
        "v 1.2.3 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n",
        "v 1e 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n",
        "v nan 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n",
        "v inf 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n",
        "v 1e400 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n",   /* overflows `real` */
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2\n",         /* too few vertices */
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 0\n",       /* index 0 */
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 4\n",       /* out of range */
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf -1 -2 -4\n",    /* before the first */
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 x\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 /3\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 99999999999\n",
        /* Malformed texture / normal fields. */
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1/foo 2/1 3/1\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1/ 2/ 3/\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1// 2// 3//\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1/1/x 2/1/1 3/1/1\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1/1/1/1 2 3\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1//- 2 3\n",
        /* Malformed vt / vn statements. */
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt\nf 1 2 3\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt x 0\nf 1 2 3\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 nan\nf 1 2 3\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 1e400\nf 1 2 3\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0\nf 1 2 3\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 inf 0\nf 1 2 3\n",
        /* References to texture coordinates / normals that do not exist. */
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1/1 2/1 3/1\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1//1 2//1 3//1\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1/-1/-1 2//-1 3/-2\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nf 1/1 2/2 3/1\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nf 1/0 2/1 3/1\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nf 1/-2 2/1 3/1\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nf 1//2 2//1 3//1\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nf 1//1 2//1 3//4294967296\n",
    };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        lobj_result r = parse_counts(bad[i], 0, 0);
        if (r != LOBJ_ERR_PARSE)
            fprintf(stderr, "  case %u: got %d\n", (unsigned)i, (int)r);
        CHECK(r == LOBJ_ERR_PARSE);
    }

    lobj_ctx *lobj = ctx();
    lobj_shape s = lobj_shape_sphere(1);
    lobj_result err = ERR_GARBAGE;
    lobj_mesh_parse_obj(lobj, NULL, 5, &s, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG && s.type == LOBJ_SHAPE_NONE);
    err = ERR_GARBAGE;
    lobj_mesh_parse_obj(lobj, NULL, 0, &s, &err);
    CHECK(err == LOBJ_ERR_PARSE && s.type == LOBJ_SHAPE_NONE);
    lobj_shutdown(lobj);
}

static void not_nul_terminated(void)
{
    /* Only `length` bytes are read: the trailing garbage is never seen. */
    const char text[] = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\nGARBAGE f 9 9 9";
    lobj_ctx *lobj = ctx();
    lobj_shape s;
    lobj_result err;
    size_t len = (size_t)(strstr(text, "GARBAGE") - text);
    lobj_mesh_parse_obj(lobj, text, len, &s, &err);
    CHECK(err == LOBJ_OK);
    if (err == LOBJ_OK)
        lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static void load_file(void)
{
    const char *path = "test_obj_tmp.obj";
    FILE *f = fopen(path, "wb");
    CHECK(f != NULL);
    if (!f)
        return;
    fwrite(cube_obj, 1, sizeof cube_obj - 1, f);
    fclose(f);

    lobj_ctx *lobj = ctx();
    lobj_shape s;
    lobj_result err = ERR_GARBAGE;
    lobj_mesh_load_obj(lobj, path, &s, &err);
    CHECK(err == LOBJ_OK && s.type == LOBJ_SHAPE_MESH);
    if (err == LOBJ_OK) {
        CHECK(lobj_mesh_triangle_count(s.mesh) == 12);
        lobj_shape_unref(lobj, &s, &err);
    }
    remove(path);

    s = lobj_shape_sphere(1);
    err = ERR_GARBAGE;
    lobj_mesh_load_obj(lobj, "no/such/file.obj", &s, &err);
    CHECK(err == LOBJ_ERR_IO && s.type == LOBJ_SHAPE_NONE);
    err = ERR_GARBAGE;
    lobj_mesh_load_obj(lobj, NULL, &s, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG && s.type == LOBJ_SHAPE_NONE);
    lobj_shutdown(lobj);
}

static void out_of_memory(void)
{
    int failures = 0;
    for (long k = 0; k < 100; k++) {
        test_alloc_state st = { 0, 0, k };
        lobj_ctx *lobj = test_ctx(&st);
        lobj_shape s = lobj_shape_sphere(1);
        lobj_result err = ERR_GARBAGE;
        lobj_mesh_parse_obj(lobj, cube_obj, sizeof cube_obj - 1, &s, &err);
        if (err == LOBJ_OK) {
            lobj_shape_unref(lobj, &s, &err);
            lobj_shutdown(lobj);
            CHECK(test_live_blocks(&st) == 0);
            break;
        }
        failures++;
        CHECK(err == LOBJ_ERR_OUT_OF_MEMORY && s.type == LOBJ_SHAPE_NONE);
        lobj_shutdown(lobj);
        CHECK(test_live_blocks(&st) == 0);
    }
    CHECK(failures >= 3); /* vertices, indices, polygon, mesh */
}

/* ---- materials ---------------------------------------------------------- */

static void usemtl_slots(void)
{
    const char text[] =
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1 1 0\n"
        "f 1 2 3\n"                    /* before any usemtl: no slot */
        "usemtl  red paint  \n"        /* name is the rest of the line */
        "f 1 2 3 4\n"                  /* quad: two triangles, slot 0 */
        "usemtl blue\n"
        "f 2 4 3\n"                    /* slot 1 */
        "usemtl red paint\n"           /* seen before: slot 0 again */
        "f 1 3 4\n"
        "usemtl unused\n";             /* a slot no triangle uses */
    lobj_ctx *lobj = ctx();
    lobj_shape s;
    lobj_result err = ERR_GARBAGE;
    lobj_mesh_parse_obj(lobj, text, sizeof text - 1, &s, &err);
    CHECK(err == LOBJ_OK);
    if (err == LOBJ_OK) {
        CHECK(lobj_mesh_triangle_count(s.mesh) == 5);
        CHECK(lobj_mesh_material_count(s.mesh) == 3);
        CHECK(strcmp(lobj_mesh_material_name(s.mesh, 0), "red paint") == 0);
        CHECK(strcmp(lobj_mesh_material_name(s.mesh, 1), "blue") == 0);
        CHECK(strcmp(lobj_mesh_material_name(s.mesh, 2), "unused") == 0);
        const uint32_t *mi = lobj_mesh_material_indices(s.mesh);
        CHECK(mi[0] == LOBJ_MESH_NO_INDEX && mi[1] == 0 && mi[2] == 0 && mi[3] == 1 &&
              mi[4] == 0);
        lobj_shape_unref(lobj, &s, &err);
    }

    /* No usemtl: no slots. */
    const char plain[] = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
    lobj_mesh_parse_obj(lobj, plain, sizeof plain - 1, &s, &err);
    CHECK(err == LOBJ_OK && lobj_mesh_material_count(s.mesh) == 0 &&
          lobj_mesh_material_indices(s.mesh) == NULL);
    lobj_shape_unref(lobj, &s, &err);

    /* usemtl without a name. */
    CHECK(parse_counts("v 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl\nf 1 2 3\n", 0, 0) ==
          LOBJ_ERR_PARSE);
    CHECK(parse_counts("v 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl   # c\nf 1 2 3\n", 0, 0) ==
          LOBJ_ERR_PARSE);
    /* mtllib is accepted by the plain loader. */
    CHECK(parse_counts("mtllib a.mtl b.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", 3,
                       1) == LOBJ_OK);
    lobj_shutdown(lobj);
}

static int write_file(const char *path, const char *text)
{
    FILE *f = fopen(path, "wb");
    if (!f)
        return 0;
    fwrite(text, 1, strlen(text), f);
    fclose(f);
    return 1;
}

static void load_with_mtl(void)
{
    const char *obj_path = "./test_obj_mtl_tmp.obj";
    CHECK(write_file(obj_path, "mtllib test_obj_mtl_a.mtl test_obj_mtl_b.mtl\n"
                               "v 0 0 0\nv 1 0 0\nv 0 1 0\n"
                               "usemtl shiny\nf 1 2 3\n"
                               "usemtl matte\nf 1 3 2\n"
                               "usemtl missing\nf 2 3 1\n"));
    CHECK(write_file("test_obj_mtl_a.mtl", "newmtl shiny\nKd 1 0 0\nmap_Kd shiny.png\n"));
    CHECK(write_file("test_obj_mtl_b.mtl", "newmtl matte\nKd 0 0 1\nd 0.5\n"
                                           "newmtl shiny\nKd 0 1 0\n"));

    test_alloc_state st = { 0, 0, -1 };
    lobj_ctx *lobj = test_ctx(&st);
    lobj_shape s;
    lobj_mtl *mtl = (lobj_mtl *)&st; /* garbage: must be overwritten */
    lobj_result err = ERR_GARBAGE;
    lobj_mesh_load_obj_with_mtl(lobj, obj_path, &s, &mtl, &err);
    CHECK(err == LOBJ_OK && s.type == LOBJ_SHAPE_MESH && mtl != NULL);
    if (err == LOBJ_OK) {
        CHECK(lobj_mtl_count(mtl) == 3);
        const lobj_mtl_material *m =
            lobj_mtl_find(mtl, lobj_mesh_material_name(s.mesh, 0));
        /* "shiny" is in both files: the first file listed wins. */
        CHECK(m && m->color.x == 1 && m->color.y == 0);
        CHECK(m && m->diffuse_map && strcmp(m->diffuse_map, "shiny.png") == 0);
        m = lobj_mtl_find(mtl, lobj_mesh_material_name(s.mesh, 1));
        CHECK(m && m->color.z == 1 && NEAR(m->color.w, (real)0.5));
        CHECK(lobj_mtl_find(mtl, lobj_mesh_material_name(s.mesh, 2)) == NULL);
        lobj_shape_unref(lobj, &s, &err);
        lobj_mtl_destroy(lobj, mtl);
    }
    lobj_shutdown(lobj);
    CHECK(test_live_blocks(&st) == 0);

    /* Every allocation failure is reported and leaks nothing. */
    int failures = 0;
    for (long k = 0; k < 200; k++) {
        test_alloc_state fs = { 0, 0, k };
        lobj = test_ctx(&fs);
        lobj_mesh_load_obj_with_mtl(lobj, obj_path, &s, &mtl, &err);
        if (err == LOBJ_OK) {
            lobj_shape_unref(lobj, &s, &err);
            lobj_mtl_destroy(lobj, mtl);
            lobj_shutdown(lobj);
            CHECK(test_live_blocks(&fs) == 0);
            break;
        }
        failures++;
        CHECK(err == LOBJ_ERR_OUT_OF_MEMORY && s.type == LOBJ_SHAPE_NONE && mtl == NULL);
        lobj_shutdown(lobj);
        CHECK(test_live_blocks(&fs) == 0);
    }
    CHECK(failures >= 5);

    /* A named MTL file that does not exist. */
    remove("test_obj_mtl_b.mtl");
    lobj = ctx();
    s = lobj_shape_sphere(1);
    err = ERR_GARBAGE;
    lobj_mesh_load_obj_with_mtl(lobj, obj_path, &s, &mtl, &err);
    CHECK(err == LOBJ_ERR_IO && s.type == LOBJ_SHAPE_NONE && mtl == NULL);

    /* An OBJ without mtllib gives an empty library. */
    CHECK(write_file(obj_path, "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n"));
    lobj_mesh_load_obj_with_mtl(lobj, obj_path, &s, &mtl, &err);
    CHECK(err == LOBJ_OK && mtl && lobj_mtl_count(mtl) == 0);
    if (err == LOBJ_OK) {
        lobj_shape_unref(lobj, &s, &err);
        lobj_mtl_destroy(lobj, mtl);
    }

    err = ERR_GARBAGE;
    lobj_mesh_load_obj_with_mtl(lobj, NULL, &s, &mtl, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG && mtl == NULL);
    lobj_mesh_load_obj_with_mtl(lobj, "no/such/file.obj", &s, &mtl, &err);
    CHECK(err == LOBJ_ERR_IO && mtl == NULL && s.type == LOBJ_SHAPE_NONE);
    lobj_shutdown(lobj);

    remove(obj_path);
    remove("test_obj_mtl_a.mtl");
}

/* Loads obj_text from a temporary OBJ file with MTL files; returns the
 * result and, on success, the number of materials. */
static lobj_result load_mtl_count(const char *obj_text, size_t *count)
{
    /* "./" gives the OBJ a directory part, so a wrongly joined absolute
     * path ("./C:/...") would not be found. */
    const char *obj_path = "./test_obj_mtlpath_tmp.obj";
    *count = 0;
    if (!write_file(obj_path, obj_text))
        return LOBJ_ERR_IO;
    lobj_ctx *lobj = ctx();
    lobj_shape s;
    lobj_mtl *mtl;
    lobj_result err = ERR_GARBAGE;
    lobj_mesh_load_obj_with_mtl(lobj, obj_path, &s, &mtl, &err);
    if (err == LOBJ_OK) {
        *count = lobj_mtl_count(mtl);
        lobj_shape_unref(lobj, &s, &err);
        lobj_mtl_destroy(lobj, mtl);
        err = LOBJ_OK;
    }
    lobj_shutdown(lobj);
    remove(obj_path);
    return err;
}

/* mtllib file names: with spaces, several per line, and absolute. */
static void mtllib_names(void)
{
    const char *tri = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
    char text[1024];
    size_t n;
    CHECK(write_file("test obj spaced.mtl", "newmtl spaced\n"));
    CHECK(write_file("test_obj_one.mtl", "newmtl one\n"));
    CHECK(write_file("test_obj_two.mtl", "newmtl two\nnewmtl three\n"));

    /* A single name containing spaces (as exporters write it). */
    snprintf(text, sizeof text, "mtllib   test obj spaced.mtl  \n%s", tri);
    CHECK(load_mtl_count(text, &n) == LOBJ_OK && n == 1);

    /* Several names on one line (the spec's form). */
    snprintf(text, sizeof text, "mtllib test_obj_one.mtl test_obj_two.mtl\n%s", tri);
    CHECK(load_mtl_count(text, &n) == LOBJ_OK && n == 3);

    /* Several mtllib lines, and an empty one, which is ignored. */
    snprintf(text, sizeof text, "mtllib test_obj_one.mtl\nmtllib\nmtllib test_obj_two.mtl\n%s",
             tri);
    CHECK(load_mtl_count(text, &n) == LOBJ_OK && n == 3);

    /* Neither the whole line nor every word exists. */
    snprintf(text, sizeof text, "mtllib test_obj_one.mtl nope.mtl\n%s", tri);
    CHECK(load_mtl_count(text, &n) == LOBJ_ERR_IO);

    /* An absolute path is used as is, not joined to the OBJ's directory. */
    char cwd[512];
    const char *have_cwd = test_getcwd(cwd, (int)sizeof cwd);
    CHECK(have_cwd != NULL);
    if (have_cwd) {
        snprintf(text, sizeof text, "mtllib %s/test_obj_one.mtl\n%s", cwd, tri);
        CHECK(load_mtl_count(text, &n) == LOBJ_OK && n == 1);
    }

    remove("test obj spaced.mtl");
    remove("test_obj_one.mtl");
    remove("test_obj_two.mtl");
}

int main(void)
{
    RUN(usemtl_slots);
    RUN(load_with_mtl);
    RUN(mtllib_names);
    RUN(cube_file);
    RUN(syntax_variants);
    RUN(uvs_and_normals);
    RUN(number_values);
    RUN(malformed);
    RUN(not_nul_terminated);
    RUN(load_file);
    RUN(out_of_memory);
    return TEST_EXIT_CODE();
}
