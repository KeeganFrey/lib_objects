/* Tests for OBJ loading (design note §6.1, phase 3): the statements and
 * index forms that are read, those that are ignored, malformed input, file
 * I/O and out-of-memory handling. */
#include "lib_objects/lobj_obj.h"
#include "lib_objects/lobj_shape.h"
#include "test_alloc.h"
#include "test_check.h"
#include "test_util.h"

#include <stdio.h>
#include <string.h>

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
    /* Negative texture / normal indices are well formed. */
    CHECK(parse_counts("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1/-1/-1 2//-1 3/-2\n", 3, 1) == LOBJ_OK);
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

int main(void)
{
    RUN(cube_file);
    RUN(syntax_variants);
    RUN(number_values);
    RUN(malformed);
    RUN(not_nul_terminated);
    RUN(load_file);
    RUN(out_of_memory);
    return TEST_EXIT_CODE();
}
