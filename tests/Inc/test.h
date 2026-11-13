/**
 ******************************************************************************
 * @file    test.h
 * @brief   主机侧（SIL）测试框架：只依赖标准 C 库，够用、够轻、失败信息够清楚
 ******************************************************************************
 * @note    为什么自己写而不是拉 Unity/CMock：
 *          1) 公共仓要能在任何一台装了 gcc 的机器上 `make check` 跑通，
 *             零第三方依赖就零安装步骤；
 *          2) 嵌入式测试真正需要的能力只有三样——断言、浮点容差、用例分组，
 *             这三样 150 行就能写完，比配一套框架省事。
 *
 *          用法（每个 *_test.c 一个 main）：
 *
 *              int main(void)
 *              {
 *                  TEST_SUITE("motor protocol");
 *
 *                  TEST_CASE("m3508 current frame layout")
 *                  {
 *                      CHECK_INT(bus_count(), 1);
 *                      CHECK_NEAR(motor.speed_rad, 12.5, 1e-5);
 *                  }
 *
 *                  return TEST_DONE();
 *              }
 *
 *          断言失败不中断用例（继续跑完，一次看到所有问题），
 *          用例之间互不影响（计数器按用例清零），最终由 TEST_DONE() 汇总并以
 *          进程退出码表达结果，CI 直接看退出码即可。
 ******************************************************************************
 */
#ifndef RM_TEST_FRAMEWORK_H
#define RM_TEST_FRAMEWORK_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* 框架实现（test.c）向这里报告用，测试代码不要直接调用 --------------------*/
void test_suite_begin(const char *name);
void test_case_begin(const char *name);
int  test_suite_end(void);

void test_count_check(void);
void test_check_failed(const char *file, int line, const char *expr);
void test_check_int_failed(const char *file, int line, const char *expr,
                           long long got, long long want);
void test_check_near_failed(const char *file, int line, const char *expr,
                            double got, double want, double tol);
void test_check_mem_failed(const char *file, int line, const char *expr,
                           const void *got, const void *want, size_t len);

/* 确定性伪随机（xorshift32）——fuzz 用例靠它复现问题 ----------------------*/
void     test_rand_reset(uint32_t seed);
uint32_t test_rand_next(void);
uint32_t test_rand_below(uint32_t limit);
uint32_t test_rand_range(uint32_t low, uint32_t high);

/* ---------------------------------------------------------------------------
 * 用例组织
 * -------------------------------------------------------------------------*/
#define TEST_SUITE(name) test_suite_begin(name)

/* 用例写成"名字 + 大括号块"：
 * 先登记名字，再用 if (1) 造一个独立的块作用域，
 * 这样各用例的局部变量互不干扰，也不会因为少写大括号而把后面串进来。 */
#define TEST_CASE(name) \
    test_case_begin(name); \
    if (1)

#define TEST_DONE() test_suite_end()

/* ---------------------------------------------------------------------------
 * 断言
 *
 * 全部先记一次 check，失败只打印不返回，方便"一次跑出全部问题"。
 * 表达式用字符串化打印，出错时能直接看到是比较了哪两个东西。
 * -------------------------------------------------------------------------*/

/** @brief 布尔断言 */
#define CHECK(cond)                                                      \
    do {                                                                 \
        test_count_check();                                              \
        if (!(cond)) {                                                   \
            test_check_failed(__FILE__, __LINE__, #cond);                \
        }                                                                \
    } while (0)

/** @brief 整数/指针相等断言（按有符号 64 位比较，够覆盖全部整型与枚举） */
#define CHECK_INT(got, want)                                             \
    do {                                                                 \
        long long test_got_  = (long long)(got);                         \
        long long test_want_ = (long long)(want);                        \
        test_count_check();                                              \
        if (test_got_ != test_want_) {                                   \
            test_check_int_failed(__FILE__, __LINE__, #got " == " #want, \
                                  test_got_, test_want_);                \
        }                                                                \
    } while (0)

/** @brief 不等断言：用来验证"确实被拒绝了" */
#define CHECK_INT_NE(got, unwant)                                        \
    do {                                                                 \
        long long test_got_    = (long long)(got);                       \
        long long test_unwant_ = (long long)(unwant);                    \
        test_count_check();                                              \
        if (test_got_ == test_unwant_) {                                 \
            test_check_int_failed(__FILE__, __LINE__,                    \
                                  #got " != " #unwant,                   \
                                  test_got_, test_unwant_);              \
        }                                                                \
    } while (0)

/** @brief 浮点断言，绝对容差。单位、量级都写进容差里，别用 1e-6 糊弄一切 */
#define CHECK_NEAR(got, want, tol)                                       \
    do {                                                                 \
        double test_got_  = (double)(got);                               \
        double test_want_ = (double)(want);                              \
        double test_tol_  = (double)(tol);                               \
        test_count_check();                                              \
        if (!(fabs(test_got_ - test_want_) <= test_tol_)) {              \
            test_check_near_failed(__FILE__, __LINE__,                   \
                                   #got " ~= " #want,                    \
                                   test_got_, test_want_, test_tol_);    \
        }                                                                \
    } while (0)

/** @brief 逐字节相等断言，用于结构体/帧内容比对 */
#define CHECK_MEM(got, want, len)                                        \
    do {                                                                 \
        const void *test_got_  = (const void *)(got);                    \
        const void *test_want_ = (const void *)(want);                   \
        size_t test_len_       = (size_t)(len);                          \
        test_count_check();                                              \
        if ((test_got_ == NULL) || (test_want_ == NULL) ||               \
            (memcmp(test_got_, test_want_, test_len_) != 0)) {           \
            test_check_mem_failed(__FILE__, __LINE__,                    \
                                  #got " == " #want,                     \
                                  test_got_, test_want_, test_len_);     \
        }                                                                \
    } while (0)

#endif /* RM_TEST_FRAMEWORK_H */
