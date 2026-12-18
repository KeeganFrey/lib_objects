/* Preset materials for tests (design note §7, §10). Approximate textbook
 * values; good enough for tests, not for engineering. */
#ifndef TEST_MATERIALS_H
#define TEST_MATERIALS_H

#include "lib_objects/lobj_material.h"

/*                                    density  static  dynamic  restitution */
#define TEST_MATERIAL_STEEL  { (real)7850, (real)0.74, (real)0.57, (real)0.60 }
#define TEST_MATERIAL_WOOD   { (real) 700, (real)0.50, (real)0.30, (real)0.40 }
#define TEST_MATERIAL_RUBBER { (real)1100, (real)1.00, (real)0.80, (real)0.85 }
#define TEST_MATERIAL_ICE    { (real) 917, (real)0.10, (real)0.03, (real)0.10 }
#define TEST_MATERIAL_WATER  { (real)1000, (real)0.00, (real)0.00, (real)0.00 }

#endif /* TEST_MATERIALS_H */
