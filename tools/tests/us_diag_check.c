/* Host check of AGV src/ultrasonic/us_diag.c (CODE_US, edge-capture version): prints the #usp / #usb lines
 * of fixed records and the error returns, for tools/tests/test_us_diag.py to compare and parse.
 * (#usr of the old busy-wait firmware, feat/us-diag f841c43, is only parsed in Python now.) */
#include <stdio.h>
#include <string.h>
#include "us_diag.h"
#include "us_guard.h"

int main(void) {
    char buf[512];
    us_diag_ping_t p;
    memset(&p, 0, sizeof(p));
    p.t_us = 1234567890123LL; p.seq = 7; p.drop = 2;
    p.m[0] = (us_diag_meas_t){ .kind = US_K_DIST,    .why = '-', .pre = 0, .stage = 1, .edges = 2, .glitch = 0,
                               .cm = 149.25f, .rise_us = 512, .w_us = 8700, .dec_us = 10010 };
    p.m[1] = (us_diag_meas_t){ .kind = US_K_UNKNOWN, .why = 'b', .pre = 1, .stage = 0, .edges = 0, .glitch = 0,
                               .cm = -1.0f, .rise_us = 0, .w_us = 0, .dec_us = 10010 };
    p.m[2] = (us_diag_meas_t){ .kind = US_K_FAR,     .why = 'r', .pre = 1, .stage = 0, .edges = 0, .glitch = 0,
                               .cm = -1.0f, .rise_us = 0, .w_us = 0, .dec_us = 10010 };
    p.m[3] = (us_diag_meas_t){ .kind = US_K_DIST,    .why = 0,   .pre = 0, .stage = 1, .edges = 4, .glitch = 1,
                               .cm = 12.3f, .rise_us = 470, .w_us = 717, .dec_us = 10010 };
    int n = us_diag_format_ping(buf, sizeof(buf), &p);
    printf("PING %d %s", n, buf);

    us_diag_blk_t b;
    memset(&b, 0, sizeof(b));
    b.t_us = 99000001LL; b.seq = 4321; b.drop = 0;
    b.blk[0] = 1; b.blk[1] = 0; b.blk[2] = 0; b.blk[3] = 1;
    b.d[0] = 15.0f; b.d[1] = 1000.0f; b.d[2] = 230.5f; b.d[3] = 19.94f;
    n = us_diag_format_blk(buf, sizeof(buf), &b);
    printf("BLK %d %s", n, buf);

    /* errors: NULL, too small buffer (no partial line counted as success) */
    printf("ERR_NULL %d\n", us_diag_format_ping(NULL, 10, &p));
    printf("ERR_SMALL %d\n", us_diag_format_ping(buf, 30, &p));
    printf("ERR_SMALL_TAIL %d\n", us_diag_format_ping(buf, (size_t)(strlen("#usp,t=1234567890123,seq=7,drop=2") + 5), &p));
    printf("KIND %c %c %c %c\n", us_diag_kind_char(US_K_UNKNOWN), us_diag_kind_char(US_K_DIST),
           us_diag_kind_char(US_K_FAR), us_diag_kind_char(9));
    return 0;
}
