/* test_main.c */
#include "unity.h"
#include <stdio.h>

extern void run_rm_core_tests(void);

void setUp(void)
{
}

void tearDown(void)
{
}

int main(void)
{
    setbuf(stdout, NULL);

    UNITY_BEGIN();
    run_rm_core_tests();
    return UNITY_END();
}
