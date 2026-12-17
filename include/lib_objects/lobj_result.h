/* Result codes shared by every lib_objects module (design note §3).
 * Kept in its own header so the math header can use it without pulling in
 * the context API. */
#ifndef LOBJ_RESULT_H
#define LOBJ_RESULT_H

#ifdef __cplusplus
extern "C" {
#endif

/* Every function that can fail always writes *err, including LOBJ_OK on
 * success. err must not be NULL. */
typedef enum {
    LOBJ_OK = 0,
    LOBJ_ERR_OUT_OF_MEMORY,
    LOBJ_ERR_INVALID_ARG
} lobj_result;

#ifdef __cplusplus
}
#endif

#endif /* LOBJ_RESULT_H */
