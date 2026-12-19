/* Tests for MTL material libraries (design note §7.1): the statements that
 * are read and their defaults, ignored statements, malformed input, lookup
 * by name, file I/O and out-of-memory handling. */
#include "lib_objects/lobj_mtl.h"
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

#define V4NEAR(a, r, g, b, al)                                                \
    (NEAR((a).x, (real)(r)) && NEAR((a).y, (real)(g)) && NEAR((a).z, (real)(b)) && \
     NEAR((a).w, (real)(al)))

static const char sample[] =
    "# Exported by some tool\n"
    "newmtl Wood\n"
    "Ka 0.1 0.1 0.1\n"
    "Kd 0.6 0.4 0.2\n"
    "Ks 0 0 0\n"
    "Ns 10\n"
    "illum 2\n"
    "map_Kd -s 2 2 1 -o 0.5 -clamp on textures/wood grain.png  \n"
    "\n"
    "newmtl  Glass pane \r\n"   /* trimmed; CRLF line ending */
    "Kd 0.5\r\n"                /* one value: grey */
    "d -halo 0.25\r\n"
    "newmtl Smoke\n"
    "Tr 0.75\n"                 /* opacity 0.25 */
    "map_Bump bump.png\n"       /* other maps are ignored */
    "newmtl Plain\n";           /* everything default */

static void parse_sample(void)
{
    lobj_ctx *lobj = ctx();
    lobj_mtl *mtl = NULL;
    lobj_result err = ERR_GARBAGE;
    lobj_mtl_parse(lobj, sample, sizeof sample - 1, &mtl, &err);
    CHECK(err == LOBJ_OK && mtl != NULL);
    if (err != LOBJ_OK) {
        lobj_shutdown(lobj);
        return;
    }
    CHECK(lobj_mtl_count(mtl) == 4);
    const lobj_mtl_material *m = lobj_mtl_materials(mtl);
    CHECK(strcmp(m[0].name, "Wood") == 0);
    CHECK(V4NEAR(m[0].color, 0.6, 0.4, 0.2, 1));
    CHECK(m[0].diffuse_map && strcmp(m[0].diffuse_map, "textures/wood grain.png") == 0);

    CHECK(strcmp(m[1].name, "Glass pane") == 0);
    CHECK(V4NEAR(m[1].color, 0.5, 0.5, 0.5, 0.25));
    CHECK(m[1].diffuse_map == NULL);

    CHECK(strcmp(m[2].name, "Smoke") == 0);
    CHECK(V4NEAR(m[2].color, 1, 1, 1, 0.25));
    CHECK(m[2].diffuse_map == NULL);

    CHECK(strcmp(m[3].name, "Plain") == 0);
    CHECK(V4NEAR(m[3].color, 1, 1, 1, 1));

    CHECK(lobj_mtl_find(mtl, "Glass pane") == &m[1]);
    CHECK(lobj_mtl_find(mtl, "glass pane") == NULL); /* case-sensitive */
    CHECK(lobj_mtl_find(mtl, "Nope") == NULL);
    CHECK(lobj_mtl_find(mtl, NULL) == NULL);

    lobj_render_material r = lobj_mtl_render_material(&m[0]);
    CHECK(V4NEAR(r.color, 0.6, 0.4, 0.2, 1) && r.texture == NULL);

    lobj_mtl_destroy(lobj, mtl);
    lobj_shutdown(lobj);
}

static void d_and_tr_last_wins(void)
{
    const char text[] = "newmtl a\nd 0.2\nTr 0.1\nnewmtl b\nTr 0.1\nd 0.2\n";
    lobj_ctx *lobj = ctx();
    lobj_mtl *mtl;
    lobj_result err;
    lobj_mtl_parse(lobj, text, sizeof text - 1, &mtl, &err);
    CHECK(err == LOBJ_OK);
    if (err == LOBJ_OK) {
        CHECK(NEAR(lobj_mtl_materials(mtl)[0].color.w, (real)0.9));
        CHECK(NEAR(lobj_mtl_materials(mtl)[1].color.w, (real)0.2));
        lobj_mtl_destroy(lobj, mtl);
    }
    lobj_shutdown(lobj);
}

static void duplicates_and_empty(void)
{
    lobj_ctx *lobj = ctx();
    lobj_mtl *mtl;
    lobj_result err;

    const char dup[] = "newmtl x\nKd 1 0 0\nnewmtl x\nKd 0 1 0\n";
    lobj_mtl_parse(lobj, dup, sizeof dup - 1, &mtl, &err);
    CHECK(err == LOBJ_OK && lobj_mtl_count(mtl) == 2);
    CHECK(lobj_mtl_find(mtl, "x") == &lobj_mtl_materials(mtl)[0]);
    lobj_mtl_destroy(lobj, mtl);

    /* No materials at all: a valid, empty library. */
    const char none[] = "# nothing here\nKa 1 1 1\n";
    lobj_mtl_parse(lobj, none, sizeof none - 1, &mtl, &err);
    CHECK(err == LOBJ_OK && mtl && lobj_mtl_count(mtl) == 0);
    CHECK(lobj_mtl_find(mtl, "x") == NULL);
    lobj_mtl_destroy(lobj, mtl);

    lobj_mtl_parse(lobj, NULL, 0, &mtl, &err);
    CHECK(err == LOBJ_OK && mtl && lobj_mtl_count(mtl) == 0);
    lobj_mtl_destroy(lobj, mtl);

    lobj_mtl_destroy(lobj, NULL); /* does nothing */
    lobj_shutdown(lobj);
}

/* Parses text, expecting failure with `want`; checks *out is NULL. */
static int fails_with(const char *text, lobj_result want)
{
    lobj_ctx *lobj = ctx();
    lobj_mtl *mtl = (lobj_mtl *)lobj; /* garbage: must be overwritten */
    lobj_result err = ERR_GARBAGE;
    lobj_mtl_parse(lobj, text, strlen(text), &mtl, &err);
    int ok = err == want && mtl == NULL;
    if (err == LOBJ_OK && mtl)
        lobj_mtl_destroy(lobj, mtl);
    lobj_shutdown(lobj);
    return ok;
}

static void malformed(void)
{
    CHECK(fails_with("newmtl\n", LOBJ_ERR_PARSE));
    CHECK(fails_with("newmtl   # only a comment\n", LOBJ_ERR_PARSE));
    CHECK(fails_with("Kd 1 1 1\nnewmtl a\n", LOBJ_ERR_PARSE)); /* before newmtl */
    CHECK(fails_with("map_Kd a.png\n", LOBJ_ERR_PARSE));
    CHECK(fails_with("newmtl a\nKd\n", LOBJ_ERR_PARSE));
    CHECK(fails_with("newmtl a\nKd 1 1\n", LOBJ_ERR_PARSE));    /* two values */
    CHECK(fails_with("newmtl a\nKd red\n", LOBJ_ERR_PARSE));
    CHECK(fails_with("Kd spectral file.rfl\nnewmtl a\n", LOBJ_ERR_PARSE)); /* before newmtl */
    CHECK(fails_with("newmtl a\nKd 1e999 0 0\n", LOBJ_ERR_PARSE));
    CHECK(fails_with("newmtl a\nd\n", LOBJ_ERR_PARSE));
    CHECK(fails_with("newmtl a\nd -halo\n", LOBJ_ERR_PARSE));
    CHECK(fails_with("newmtl a\nTr x\n", LOBJ_ERR_PARSE));
    CHECK(fails_with("newmtl a\nmap_Kd\n", LOBJ_ERR_PARSE));
    CHECK(fails_with("newmtl a\nmap_Kd -s 1 1 1\n", LOBJ_ERR_PARSE)); /* no file */
    CHECK(fails_with("newmtl a\nmap_Kd -mm 0\n", LOBJ_ERR_PARSE));

    lobj_ctx *lobj = ctx();
    lobj_mtl *mtl = (lobj_mtl *)lobj;
    lobj_result err = ERR_GARBAGE;
    lobj_mtl_parse(lobj, NULL, 5, &mtl, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG && mtl == NULL);
    lobj_shutdown(lobj);
}

/* "Kd spectral ..." and "Kd xyz ..." are skipped: the color stays at its
 * default, or at an earlier Kd, and the rest of the file still loads. */
static void kd_other_forms_skipped(void)
{
    const char text[] = "newmtl spec\nKd spectral wood.rfl 0.5\nmap_Kd w.png\n"
                        "newmtl xyz\nKd 0.2 0.3 0.4\nKd xyz 0.1 0.2 0.3\n"
                        "newmtl after\nKd 0 1 0\n";
    lobj_ctx *lobj = ctx();
    lobj_mtl *mtl;
    lobj_result err = ERR_GARBAGE;
    lobj_mtl_parse(lobj, text, sizeof text - 1, &mtl, &err);
    CHECK(err == LOBJ_OK);
    if (err == LOBJ_OK) {
        const lobj_mtl_material *m = lobj_mtl_materials(mtl);
        CHECK(lobj_mtl_count(mtl) == 3);
        CHECK(V4NEAR(m[0].color, 1, 1, 1, 1));
        CHECK(m[0].diffuse_map && strcmp(m[0].diffuse_map, "w.png") == 0);
        CHECK(V4NEAR(m[1].color, 0.2, 0.3, 0.4, 1));
        CHECK(V4NEAR(m[2].color, 0, 1, 0, 1));
        lobj_mtl_destroy(lobj, mtl);
    }
    lobj_shutdown(lobj);
}

static void ignored_statements_ok(void)
{
    const char text[] = "Ka x y z\nnewmtl a\nNs ???\nillum\nmap_Kd -bm 0.5 b.png\n";
    lobj_ctx *lobj = ctx();
    lobj_mtl *mtl;
    lobj_result err;
    lobj_mtl_parse(lobj, text, sizeof text - 1, &mtl, &err);
    CHECK(err == LOBJ_OK);
    if (err == LOBJ_OK) {
        CHECK(strcmp(lobj_mtl_materials(mtl)[0].diffuse_map, "b.png") == 0);
        lobj_mtl_destroy(lobj, mtl);
    }
    lobj_shutdown(lobj);
}

static void load_file(void)
{
    const char *path = "test_mtl_tmp.mtl";
    FILE *f = fopen(path, "wb");
    CHECK(f != NULL);
    if (!f)
        return;
    fwrite(sample, 1, sizeof sample - 1, f);
    fclose(f);

    lobj_ctx *lobj = ctx();
    lobj_mtl *mtl;
    lobj_result err = ERR_GARBAGE;
    lobj_mtl_load(lobj, path, &mtl, &err);
    CHECK(err == LOBJ_OK && mtl && lobj_mtl_count(mtl) == 4);
    if (err == LOBJ_OK)
        lobj_mtl_destroy(lobj, mtl);
    remove(path);

    err = ERR_GARBAGE;
    lobj_mtl_load(lobj, "no/such/file.mtl", &mtl, &err);
    CHECK(err == LOBJ_ERR_IO && mtl == NULL);
    err = ERR_GARBAGE;
    lobj_mtl_load(lobj, NULL, &mtl, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG && mtl == NULL);
    lobj_shutdown(lobj);
}

static void out_of_memory(void)
{
    int failures = 0;
    for (long k = 0; k < 100; k++) {
        test_alloc_state st = { 0, 0, k };
        lobj_ctx *lobj = test_ctx(&st);
        lobj_mtl *mtl = (lobj_mtl *)lobj;
        lobj_result err = ERR_GARBAGE;
        lobj_mtl_parse(lobj, sample, sizeof sample - 1, &mtl, &err);
        if (err == LOBJ_OK) {
            CHECK(test_live_blocks(&st) == 2); /* context + library */
            lobj_mtl_destroy(lobj, mtl);
            lobj_shutdown(lobj);
            CHECK(test_live_blocks(&st) == 0);
            break;
        }
        failures++;
        CHECK(err == LOBJ_ERR_OUT_OF_MEMORY && mtl == NULL);
        lobj_shutdown(lobj);
        CHECK(test_live_blocks(&st) == 0);
    }
    CHECK(failures >= 3); /* builder, entries, strings, library */
}

int main(void)
{
    RUN(parse_sample);
    RUN(d_and_tr_last_wins);
    RUN(duplicates_and_empty);
    RUN(malformed);
    RUN(kd_other_forms_skipped);
    RUN(ignored_statements_ok);
    RUN(load_file);
    RUN(out_of_memory);
    return TEST_EXIT_CODE();
}
