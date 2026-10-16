#ifndef RM_COMMON_TEST_H
#define RM_COMMON_TEST_H

#include <math.h>
#include <stdio.h>

static unsigned int test_checks;
static unsigned int test_failures;

#define TEST_ASSERT_TRUE(condition) do { \
    test_checks++; \
    if (!(condition)) { \
        test_failures++; \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
    } \
} while (0)

#define TEST_ASSERT_EQ_INT(actual, expected) do { \
    long test_actual_value = (long)(actual); \
    long test_expected_value = (long)(expected); \
    test_checks++; \
    if (test_actual_value != test_expected_value) { \
        test_failures++; \
        printf("FAIL %s:%d: got %ld, expected %ld\n", \
               __FILE__, __LINE__, test_actual_value, test_expected_value); \
    } \
} while (0)

#define TEST_ASSERT_EQ_U16(actual, expected) \
    TEST_ASSERT_EQ_INT((unsigned int)(actual), (unsigned int)(expected))

#define TEST_ASSERT_NEAR(actual, expected, tolerance) do { \
    double test_actual_value = (double)(actual); \
    double test_expected_value = (double)(expected); \
    double test_tolerance_value = (double)(tolerance); \
    test_checks++; \
    if (fabs(test_actual_value - test_expected_value) > test_tolerance_value) { \
        test_failures++; \
        printf("FAIL %s:%d: got %.9g, expected %.9g +/- %.9g\n", \
               __FILE__, __LINE__, test_actual_value, test_expected_value, test_tolerance_value); \
    } \
} while (0)

static int test_finish(const char *suite_name)
{
    if (test_failures != 0U) {
        printf("%s: FAILED (%u checks, %u failures)\n", suite_name, test_checks, test_failures);
        return 1;
    }

    printf("%s: PASSED (%u checks)\n", suite_name, test_checks);
    return 0;
}

#endif
