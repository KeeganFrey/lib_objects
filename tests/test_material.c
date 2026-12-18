/* Tests for lobj_material.h (design note §7) and the test presets, used
 * together with the mass properties of a shape. */
#include "lib_objects/lobj_mass.h"
#include "lib_objects/lobj_material.h"
#include "test_check.h"
#include "test_materials.h"
#include "test_util.h"

static void presets_are_valid(void)
{
    const lobj_material presets[] = {
        TEST_MATERIAL_STEEL, TEST_MATERIAL_WOOD, TEST_MATERIAL_RUBBER,
        TEST_MATERIAL_ICE, TEST_MATERIAL_WATER,
    };
    for (size_t i = 0; i < sizeof presets / sizeof presets[0]; i++)
        CHECK(lobj_material_is_valid(&presets[i]));
}

static void make_and_validate(void)
{
    lobj_material m = lobj_material_make(1000, (real)0.5, (real)0.4, (real)0.3);
    CHECK(m.density == 1000 && m.static_friction == (real)0.5 &&
          m.dynamic_friction == (real)0.4 && m.restitution == (real)0.3);
    CHECK(lobj_material_is_valid(&m));

    /* Restitution bounds are inclusive. */
    m.restitution = 0;
    CHECK(lobj_material_is_valid(&m));
    m.restitution = 1;
    CHECK(lobj_material_is_valid(&m));
}

static void invalid_materials(void)
{
    lobj_material ok = lobj_material_make(1000, (real)0.5, (real)0.4, (real)0.3);
    lobj_material m;

    m = ok; m.density = 0;                   CHECK(!lobj_material_is_valid(&m));
    m = ok; m.density = -1;                  CHECK(!lobj_material_is_valid(&m));
    m = ok; m.density = (real)NAN;           CHECK(!lobj_material_is_valid(&m));
    m = ok; m.density = (real)INFINITY;      CHECK(!lobj_material_is_valid(&m));
    m = ok; m.static_friction = -(real)0.1;  CHECK(!lobj_material_is_valid(&m));
    m = ok; m.static_friction = (real)NAN;   CHECK(!lobj_material_is_valid(&m));
    m = ok; m.dynamic_friction = -1;         CHECK(!lobj_material_is_valid(&m));
    m = ok; m.dynamic_friction = (real)INFINITY; CHECK(!lobj_material_is_valid(&m));
    m = ok; m.restitution = -(real)0.01;     CHECK(!lobj_material_is_valid(&m));
    m = ok; m.restitution = (real)1.01;      CHECK(!lobj_material_is_valid(&m));
    m = ok; m.restitution = (real)NAN;       CHECK(!lobj_material_is_valid(&m));
}

static void render_material(void)
{
    lobj_render_material r = lobj_render_material_color(lobj_vec4_make(1, 0, 0, 1));
    CHECK(r.texture == NULL);
    CHECK(r.color.x == 1 && r.color.y == 0 && r.color.z == 0 && r.color.w == 1);
}

static void material_density_drives_mass(void)
{
    lobj_material steel = TEST_MATERIAL_STEEL;
    lobj_shape s = lobj_shape_box(V3(0.5, 0.5, 0.5)); /* 1 m^3 */
    lobj_result err = ERR_GARBAGE;
    lobj_mass_props mp = lobj_mass_props_from_shape(&s, steel.density, &err);
    CHECK(err == LOBJ_OK);
    CHECK(NEAR(mp.mass, 7850));
}

int main(void)
{
    RUN(presets_are_valid);
    RUN(make_and_validate);
    RUN(invalid_materials);
    RUN(render_material);
    RUN(material_density_drives_mass);
    return TEST_EXIT_CODE();
}
