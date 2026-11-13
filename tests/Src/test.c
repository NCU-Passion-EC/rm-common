/**
 ******************************************************************************
 * @file    test.c
 * @brief   SIL 测试框架实现：用例计数、失败打印、确定性随机数
 ******************************************************************************
 */
#include "test.h"

/* 内部状态 ----------------------------------------------------------------*/
static const char *g_suite_name   = "suite";
static const char *g_case_name    = "(no case)";
static unsigned    g_cases        = 0U;
static unsigned    g_checks       = 0U;
static unsigned    g_failures     = 0U;
static unsigned    g_case_failed  = 0U;
static int         g_case_reported_ok = 0;

/* 确定性伪随机（xorshift32）：
 * 不用 rand()，因为它的序列随 libc 而变，测试就不可复现了。
 * 这里固定种子 → 每次运行喂给被测代码的"噪声"完全一样，
 * 一旦某次 fuzz 抓到越界，下次还能原地复现。 */
static uint32_t g_rand_state = 0x12345678U;

void test_rand_reset(uint32_t seed)
{
    g_rand_state = (seed == 0U) ? 0x12345678U : seed;
}

uint32_t test_rand_next(void)
{
    uint32_t x = g_rand_state;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g_rand_state = x;
    return x;
}

uint32_t test_rand_below(uint32_t limit)
{
    if (limit == 0U) {
        return 0U;
    }
    return test_rand_next() % limit;
}

uint32_t test_rand_range(uint32_t low, uint32_t high)
{
    if (high <= low) {
        return low;
    }
    return low + test_rand_below(high - low + 1U);
}

/* 用例生命周期 ------------------------------------------------------------*/
void test_suite_begin(const char *name)
{
    g_suite_name = (name != NULL) ? name : "suite";
    g_cases      = 0U;
    g_checks     = 0U;
    g_failures   = 0U;

    printf("[%s]\n", g_suite_name);
}

void test_case_begin(const char *name)
{
    g_case_name        = (name != NULL) ? name : "(unnamed)";
    g_cases++;
    g_case_failed      = 0U;
    g_case_reported_ok = 0;
}

int test_suite_end(void)
{
    /* 最后一个用例若全通过，补一行 ok，保证每个用例都有结论 */
    if ((g_case_reported_ok == 0) && (g_case_failed == 0U) && (g_cases != 0U)) {
        printf("  ok    %s\n", g_case_name);
    }

    if (g_failures != 0U) {
        printf("%s: FAILED (%u cases, %u checks, %u failures)\n",
               g_suite_name, g_cases, g_checks, g_failures);
        return 1;
    }

    printf("%s: PASSED (%u cases, %u checks)\n", g_suite_name, g_cases, g_checks);
    return 0;
}

/* 断言失败汇报 ------------------------------------------------------------*/
void test_count_check(void)
{
    g_checks++;
}

static void case_fail_header(const char *file, int line)
{
    g_failures++;
    g_case_failed++;

    if (g_case_reported_ok == 0) {
        printf("  FAIL  %s\n", g_case_name);
        g_case_reported_ok = 1;
    }
    /* 只打印文件名不打印目录，日志短一点 */
    printf("        %s:%d: ", file, line);
}

void test_check_failed(const char *file, int line, const char *expr)
{
    case_fail_header(file, line);
    printf("%s 不成立\n", expr);
}

void test_check_int_failed(const char *file, int line, const char *expr,
                           long long got, long long want)
{
    case_fail_header(file, line);
    printf("%s  实际 %lld / 期望 %lld\n", expr, got, want);
}

void test_check_near_failed(const char *file, int line, const char *expr,
                            double got, double want, double tol)
{
    case_fail_header(file, line);
    printf("%s  实际 %.9g / 期望 %.9g (容差 %.3g, 偏差 %.3g)\n",
           expr, got, want, tol, fabs(got - want));
}

void test_check_mem_failed(const char *file, int line, const char *expr,
                           const void *got, const void *want, size_t len)
{
    const unsigned char *a = (const unsigned char *)got;
    const unsigned char *b = (const unsigned char *)want;
    size_t i;

    case_fail_header(file, line);
    printf("%s  字节内容不同\n", expr);

    if ((a == NULL) || (b == NULL)) {
        printf("        指针为空 (got=%p want=%p)\n", got, want);
        return;
    }

    for (i = 0U; i < len; i++) {
        if (a[i] != b[i]) {
            printf("        偏移 %u: 实际 0x%02X / 期望 0x%02X\n",
                   (unsigned)i, a[i], b[i]);
            return;
        }
    }
}
