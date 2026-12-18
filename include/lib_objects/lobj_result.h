/**
 * @file lobj_result.h
 * @brief Result codes shared by every lib_objects module (design note §3).
 *
 * Kept in its own header so the math header can use it without pulling in
 * the context API.
 */
#ifndef LOBJ_RESULT_H
#define LOBJ_RESULT_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Outcome of a function that can fail.
 *
 * Every function that can fail takes a `lobj_result *err` and **always**
 * writes it, including LOBJ_OK on success, so callers never need to
 * initialize it. `err` must not be NULL.
 */
typedef enum {
    LOBJ_OK = 0,            /**< Success. */
    LOBJ_ERR_OUT_OF_MEMORY, /**< The allocator returned NULL. */
    LOBJ_ERR_INVALID_ARG,   /**< An argument, or a value computed from the
                                 arguments, was out of range. */
    LOBJ_ERR_IO,            /**< A file could not be opened or read. */
    LOBJ_ERR_PARSE          /**< File contents were malformed. */
} lobj_result;

#ifdef __cplusplus
}
#endif

#endif /* LOBJ_RESULT_H */
