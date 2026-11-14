/* Host check of AGV src/ultrasonic/us_diag.c (CODE_US): prints the #usr / #usb lines of fixed records
 * and the error returns, for tools/tests/test_us_diag.py to compare and parse. */
#include <stdio.h>
#include <string.h>
#include "us_diag.h"

int main(void) {
    char buf[512];
    us_diag_cycle_t c;
    memset(&c, 0, sizeof(c));
    c.t_us = 1234567890123LL; c.cyc = 7; c.cyc_us = 85123; c.drop = 2;
    us_diag_sample_t s0 = { .t_trig = 1234567890123LL, .rise_us = 512, .w_us = 8700, .gap_us = 35,
                            .dtp_us = 22000, .pre = 0, .res = US_DIAG_RES_OK };
    us_diag_sample_t s1 = { .rise_us = 0, .w_us = 0, .gap_us = 5002, .dtp_us = 15001, .pre = 1,
                            .res = US_DIAG_RES_NORISE };
    us_diag_sample_t s2 = { .rise_us = 480, .w_us = 12001, .gap_us = 7, .dtp_us = 22500, .pre = 0,
                            .res = US_DIAG_RES_TMO };
    us_diag_sample_t s3 = { .rise_us = 470, .w_us = 50, .gap_us = 4, .dtp_us = 13000, .pre = 0,
                            .res = US_DIAG_RES_RNG };
    c.s[0] = s0; c.s[1] = s1; c.s[2] = s2; c.s[3] = s3;
    c.d_f[0] = 149.2f; c.d_f[1] = -1.0f; c.d_f[2] = 12.3f; c.d_f[3] = -1.0f;
    c.nv[0] = 3; c.nv[1] = 0; c.nv[2] = 1; c.nv[3] = 2;
    int n = us_diag_format_cycle(buf, sizeof(buf), &c);
    printf("CYCLE %d %s", n, buf);

    us_diag_blk_t b;
    memset(&b, 0, sizeof(b));
    b.t_us = 99000001LL; b.seq = 4321; b.drop = 0;
    b.blk[0] = 1; b.blk[1] = 0; b.blk[2] = 0; b.blk[3] = 1;
    b.d[0] = 15.0f; b.d[1] = -1.0f; b.d[2] = 230.5f; b.d[3] = 19.94f;
    n = us_diag_format_blk(buf, sizeof(buf), &b);
    printf("BLK %d %s", n, buf);

    /* errors: NULL, too small buffer (no partial line counted as success) */
    printf("ERR_NULL %d\n", us_diag_format_cycle(NULL, 10, &c));
    printf("ERR_SMALL %d\n", us_diag_format_cycle(buf, 40, &c));
    printf("ERR_SMALL_TAIL %d\n", us_diag_format_cycle(buf, (size_t)(strlen("#usr,t=1234567890123,cyc=7,cyc_us=85123,drop=2") + 5), &c));
    printf("RES %s %s %s %s %s\n", us_diag_res_name(0), us_diag_res_name(1), us_diag_res_name(2),
           us_diag_res_name(3), us_diag_res_name(9));
    return 0;
}
