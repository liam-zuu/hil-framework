/* Host check of AGV src/ultrasonic/us_guard.c (CODE_US fix, design sec. 11): lock / unlock / slow zone.
 * Prints PASS/FAIL lines; tools/tests/test_us_guard.py requires no FAIL and the PASS count. */
#include <stdio.h>
#include <math.h>
#include "us_guard.h"

static int n_fail = 0, n_pass = 0;
#define CHECK(cond, name) do { if (cond) { n_pass++; printf("PASS %s\n", name); } \
                               else { n_fail++; printf("FAIL %s (line %d)\n", name, __LINE__); } } while (0)
#define FEQ(a, b) (fabsf((a) - (b)) < 1e-4f)

static us_guard_cfg_t C;
static const bool NONE[4] = { false, false, false, false };
static const bool FWD[4]  = { true,  false, false, false };

static void d(us_guard_t *g, int i, float cm) { us_guard_sample(g, &C, i, US_K_DIST, cm); }
static void far(us_guard_t *g, int i)         { us_guard_sample(g, &C, i, US_K_FAR, 0.0f); }
static void unk(us_guard_t *g, int i)         { us_guard_sample(g, &C, i, US_K_UNKNOWN, 0.0f); }

int main(void) {
    us_guard_cfg_default(&C);
    us_guard_t g;

    /* 1. one lone short sample among FAR samples does not lock (old filter let it through) */
    us_guard_reset(&g);
    far(&g, 0); far(&g, 0); d(&g, 0, 8.0f); far(&g, 0); far(&g, 0);
    CHECK(!g.locked[0], "lone_short_no_lock");
    CHECK(g.locks == 0, "lone_short_no_lock_count");

    /* 2. two consecutive < 30 cm lock; return value reports the change on the 2nd */
    us_guard_reset(&g);
    far(&g, 0);
    CHECK(!us_guard_sample(&g, &C, 0, US_K_DIST, 25.0f), "first_near_no_change");
    CHECK(us_guard_sample(&g, &C, 0, US_K_DIST, 24.0f), "second_near_locks");
    CHECK(g.locked[0] && g.locks == 1, "locked_after_two");

    /* 3. exactly lock_cm is not near; 30..40 neither near nor far */
    us_guard_reset(&g);
    d(&g, 0, 30.0f); d(&g, 0, 30.0f);
    CHECK(!g.locked[0], "at_lock_cm_not_near");

    /* 4. UNKNOWN does not break the near run (busy sample between two near ones) */
    us_guard_reset(&g);
    d(&g, 1, 20.0f); unk(&g, 1); d(&g, 1, 20.0f);
    CHECK(g.locked[1], "unknown_keeps_near_run");

    /* 5. locked + throttle held: far samples alone never unlock */
    us_guard_reset(&g);
    d(&g, 0, 20.0f); d(&g, 0, 20.0f);
    for (int k = 0; k < 20; k++) { far(&g, 0); us_guard_intent(&g, &C, FWD); }
    CHECK(g.locked[0], "held_throttle_stays_locked");

    /* 6. far run >= 6 and a released tick inside the run -> unlock; 5 far is not enough */
    us_guard_reset(&g);
    d(&g, 0, 20.0f); d(&g, 0, 20.0f);
    for (int k = 0; k < 5; k++) { far(&g, 0); us_guard_intent(&g, &C, NONE); }
    CHECK(g.locked[0], "five_far_not_enough");
    far(&g, 0);
    CHECK(!g.locked[0], "six_far_and_released_unlocks");

    /* 7. released BEFORE the far run does not count (release, then hold, then obstacle leaves) */
    us_guard_reset(&g);
    d(&g, 0, 20.0f); d(&g, 0, 20.0f);
    us_guard_intent(&g, &C, NONE);                     /* stick back while still near */
    d(&g, 0, 20.0f);
    for (int k = 0; k < 10; k++) { far(&g, 0); us_guard_intent(&g, &C, FWD); }
    CHECK(g.locked[0], "release_before_far_run_ignored");
    us_guard_intent(&g, &C, NONE);
    CHECK(!g.locked[0], "release_inside_far_run_unlocks");

    /* 8. a sample in 30..40 cm breaks the far run */
    us_guard_reset(&g);
    d(&g, 0, 20.0f); d(&g, 0, 20.0f);
    for (int k = 0; k < 5; k++) { far(&g, 0); us_guard_intent(&g, &C, NONE); }
    d(&g, 0, 35.0f); us_guard_intent(&g, &C, NONE);
    far(&g, 0); us_guard_intent(&g, &C, NONE);
    CHECK(g.locked[0], "mid_band_breaks_far_run");

    /* 9. directions are independent */
    us_guard_reset(&g);
    d(&g, 2, 10.0f); d(&g, 2, 10.0f);
    CHECK(g.locked[2] && !g.locked[0] && !g.locked[1] && !g.locked[3], "independent_dirs");

    /* 10. clamp: locked front -> vx>0 to 0, vx<0 kept; other axes untouched */
    us_guard_reset(&g);
    d(&g, 0, 10.0f); d(&g, 0, 10.0f);
    float vx = 0.5f, vy = 0.3f;
    CHECK(us_guard_clamp(&g, &C, &vx, &vy) && FEQ(vx, 0.0f) && FEQ(vy, 0.3f), "clamp_locked_front");
    vx = -0.5f; vy = 0.0f;
    CHECK(!us_guard_clamp(&g, &C, &vx, &vy) && FEQ(vx, -0.5f), "clamp_back_away_free");
    us_guard_reset(&g);
    d(&g, 3, 10.0f); d(&g, 3, 10.0f);
    vx = 0.0f; vy = -0.4f;
    CHECK(us_guard_clamp(&g, &C, &vx, &vy) && FEQ(vy, 0.0f), "clamp_locked_right");
    vy = 0.4f;
    CHECK(!us_guard_clamp(&g, &C, &vx, &vy) && FEQ(vy, 0.4f), "clamp_left_free_when_right_locked");

    /* 11. slow zone: vmax from max of last two distances; linear 30..80 -> 0.15..1.0 */
    us_guard_reset(&g);
    d(&g, 0, 55.0f);
    CHECK(us_guard_vmax(&g, &C, 0) < 0.0f, "slow_needs_two_samples");
    d(&g, 0, 55.0f);
    CHECK(FEQ(us_guard_vmax(&g, &C, 0), 0.15f + 0.85f * 0.5f), "slow_mid_linear");
    d(&g, 0, 35.0f);                                    /* max(55, 35) = 55 */
    CHECK(FEQ(us_guard_vmax(&g, &C, 0), 0.15f + 0.85f * 0.5f), "slow_uses_max_of_two");
    d(&g, 0, 35.0f);
    CHECK(FEQ(us_guard_vmax(&g, &C, 0), 0.15f + 0.85f * 0.1f), "slow_near_35");
    us_guard_reset(&g);
    far(&g, 0); d(&g, 0, 25.0f);                        /* lone short after FAR: max = FAR -> no limit */
    CHECK(us_guard_vmax(&g, &C, 0) < 0.0f, "lone_short_no_slowdown");
    d(&g, 0, 25.0f);                                    /* now locked */
    CHECK(FEQ(us_guard_vmax(&g, &C, 0), 0.0f), "locked_vmax_zero");
    us_guard_reset(&g);
    d(&g, 0, 80.0f); d(&g, 0, 90.0f);
    CHECK(us_guard_vmax(&g, &C, 0) < 0.0f, "beyond_slow_cm_free");
    us_guard_reset(&g);
    d(&g, 0, 60.0f); d(&g, 0, 60.0f);
    vx = 0.9f; vy = 0.0f;
    CHECK(us_guard_clamp(&g, &C, &vx, &vy) && FEQ(vx, 0.15f + 0.85f * 0.6f), "clamp_slow_zone");
    vx = 0.2f;
    CHECK(!us_guard_clamp(&g, &C, &vx, &vy) && FEQ(vx, 0.2f), "slow_zone_below_limit_untouched");

    /* 12. unknown_n UNKNOWN in a row -> fault, counts as near -> locks after lock_n more */
    us_guard_reset(&g);
    for (int k = 0; k < 9; k++) unk(&g, 0);
    CHECK(!g.fault[0] && !g.locked[0], "nine_unknown_hold");
    unk(&g, 0);
    CHECK(g.fault[0] && !g.locked[0], "tenth_unknown_fault");
    unk(&g, 0);
    CHECK(g.locked[0], "fault_locks");
    far(&g, 0);
    CHECK(!g.fault[0], "known_sample_clears_fault");

    /* 13. any_locked, bad index */
    CHECK(us_guard_any_locked(&g), "any_locked");
    CHECK(!us_guard_sample(&g, &C, 7, US_K_DIST, 1.0f) && us_guard_vmax(&g, &C, -1) < 0.0f, "bad_index");

    /* 14. unlock check in us_guard_sample too (released already set, 6th far arrives) */
    us_guard_reset(&g);
    d(&g, 0, 20.0f); d(&g, 0, 20.0f);
    far(&g, 0); us_guard_intent(&g, &C, NONE);
    for (int k = 0; k < 4; k++) far(&g, 0);
    CHECK(g.locked[0], "five_far_released_still_locked");
    CHECK(us_guard_sample(&g, &C, 0, US_K_FAR, 0.0f) && !g.locked[0], "sixth_far_unlocks_in_sample");

    /* 15. release while still near (no far run yet), then throttle held through 6 far: stays locked */
    us_guard_reset(&g);
    d(&g, 0, 20.0f); d(&g, 0, 20.0f);
    us_guard_intent(&g, &C, NONE);
    for (int k = 0; k < 6; k++) { far(&g, 0); us_guard_intent(&g, &C, FWD); }
    CHECK(g.locked[0], "release_with_no_far_run_ignored");

    /* 16. release inside a far run that is then broken by a mid-band sample does not carry over */
    us_guard_reset(&g);
    d(&g, 0, 20.0f); d(&g, 0, 20.0f);
    far(&g, 0); us_guard_intent(&g, &C, NONE);
    d(&g, 0, 35.0f);
    for (int k = 0; k < 6; k++) { far(&g, 0); us_guard_intent(&g, &C, FWD); }
    CHECK(g.locked[0], "release_does_not_carry_over_broken_run");

    /* 17. US-3 (Codex round 1): six FAR while the throttle is held, then UNKNOWN, release at that tick:
     *     no unlock (no six far in a row any more) */
    us_guard_reset(&g);
    d(&g, 0, 20.0f); d(&g, 0, 20.0f);
    for (int k = 0; k < 6; k++) { far(&g, 0); us_guard_intent(&g, &C, FWD); }
    unk(&g, 0);
    us_guard_intent(&g, &C, NONE);
    CHECK(g.locked[0], "us3_unknown_cuts_far_run_no_unlock_on_release");

    /* 18. US-3: FAR x5, UNKNOWN, FAR with release every tick is not six far in a row */
    us_guard_reset(&g);
    d(&g, 0, 20.0f); d(&g, 0, 20.0f);
    for (int k = 0; k < 5; k++) { far(&g, 0); us_guard_intent(&g, &C, NONE); }
    unk(&g, 0); us_guard_intent(&g, &C, NONE);
    far(&g, 0); us_guard_intent(&g, &C, NONE);
    CHECK(g.locked[0], "us3_five_far_unknown_far_not_six");
    for (int k = 0; k < 5; k++) { far(&g, 0); us_guard_intent(&g, &C, NONE); }
    CHECK(!g.locked[0], "us3_six_far_after_unknown_unlock");

    /* 19. US-3: UNKNOWN still does not break the NEAR run (case 4 kept) and does not count as near */
    us_guard_reset(&g);
    d(&g, 0, 20.0f); unk(&g, 0); unk(&g, 0);
    CHECK(!g.locked[0], "unknown_not_counted_as_near");
    d(&g, 0, 20.0f);
    CHECK(g.locked[0], "near_unknown_unknown_near_locks");

    /* ── US2-1 (Codex round 2): us_feed_* — queue items carry the ping time and number ───────────── */
    us_feed_t f;
    const int64_t P = 50000;                          /* ping period */
#define ITEM(i, kind, cm, n, tnow) us_feed_item(&f, &g, &C, (i), (kind), (cm), (int64_t)(n) * P, (n), (tnow))

    /* 20. normal flow: consecutive pings, taken out 30 ms after the ping: lock, then 6 far + release unlock */
    us_guard_reset(&g); us_feed_reset(&f, 0, 0);
    ITEM(0, US_K_DIST, 20.0f, 1, 1 * P + 30000); ITEM(0, US_K_DIST, 20.0f, 2, 2 * P + 30000);
    CHECK(g.locked[0], "us21_feed_locks");
    for (int n = 3; n <= 8; n++) { ITEM(0, US_K_FAR, 0.0f, n, n * P + 30000); us_guard_intent(&g, &C, NONE); }
    CHECK(!g.locked[0] && f.n_gap == 0 && f.n_old == 0, "us21_feed_normal_unlocks");

    /* 21. overflow counter changed: UNKNOWN for all 4 BEFORE the queued items, so 5 far + overflow + 1 far
     *     (queued, fresh) is not six far in a row */
    us_guard_reset(&g); us_feed_reset(&f, 0, 0);
    ITEM(0, US_K_DIST, 20.0f, 1, 1 * P + 30000); ITEM(0, US_K_DIST, 20.0f, 2, 2 * P + 30000);
    for (int n = 3; n <= 7; n++) { ITEM(0, US_K_FAR, 0.0f, n, n * P + 30000); us_guard_intent(&g, &C, NONE); }
    CHECK(us_feed_overflow(&f, &g, &C, 1, 8 * P + 30000), "us21_overflow_reported");
    CHECK(!us_feed_overflow(&f, &g, &C, 1, 8 * P + 40000), "us21_overflow_once_per_change");
    ITEM(0, US_K_FAR, 0.0f, 8, 8 * P + 40000); us_guard_intent(&g, &C, NONE);
    CHECK(g.locked[0] && f.n_ovf == 1, "us21_overflow_cuts_far_run");

    /* 22. ping gap (item of ping 8 lost): UNKNOWN before ping 9, no unlock from 5 far + 1 far */
    us_guard_reset(&g); us_feed_reset(&f, 0, 0);
    ITEM(0, US_K_DIST, 20.0f, 1, 1 * P + 30000); ITEM(0, US_K_DIST, 20.0f, 2, 2 * P + 30000);
    for (int n = 3; n <= 7; n++) { ITEM(0, US_K_FAR, 0.0f, n, n * P + 30000); us_guard_intent(&g, &C, NONE); }
    ITEM(0, US_K_FAR, 0.0f, 9, 9 * P + 30000); us_guard_intent(&g, &C, NONE);
    CHECK(g.locked[0] && f.n_gap == 1, "us21_ping_gap_cuts_far_run");
    for (int n = 10; n <= 14; n++) { ITEM(0, US_K_FAR, 0.0f, n, n * P + 30000); us_guard_intent(&g, &C, NONE); }
    CHECK(!g.locked[0], "us21_six_far_after_gap_unlocks");

    /* 23. item taken out 150 ms after its ping (control stalled): used as UNKNOWN */
    us_guard_reset(&g); us_feed_reset(&f, 0, 0);
    ITEM(0, US_K_DIST, 20.0f, 1, 1 * P + 30000); ITEM(0, US_K_DIST, 20.0f, 2, 2 * P + 30000);
    for (int n = 3; n <= 7; n++) { ITEM(0, US_K_FAR, 0.0f, n, n * P + 30000); us_guard_intent(&g, &C, NONE); }
    ITEM(0, US_K_FAR, 0.0f, 8, 8 * P + 150000); us_guard_intent(&g, &C, NONE);
    CHECK(g.locked[0] && f.n_old == 1, "us21_old_item_unknown");
    ITEM(0, US_K_FAR, 0.0f, 9, 9 * P + US_ITEM_MAX_AGE_US);   /* exactly the limit: still fresh */
    CHECK(f.n_old == 1, "us21_age_limit_inclusive");

    /* 24. sensor age by the PING time, not by the take-out time: ping at 0.05 s taken out at 0.14 s,
     *     stale at 0.26 s (> 200 ms after the ping) although only 120 ms after the take-out */
    us_guard_reset(&g); us_feed_reset(&f, 0, 0);
    us_feed_item(&f, &g, &C, 0, US_K_FAR, 0.0f, 50000, 1, 140000);
    for (int i = 1; i < 4; i++) us_feed_item(&f, &g, &C, i, US_K_FAR, 0.0f, 230000, 5, 235000);
    us_feed_stale(&f, &g, &C, 240000, false);
    CHECK(f.n_stale == 0, "us21_not_stale_at_190ms");
    us_feed_stale(&f, &g, &C, 260000, false);
    CHECK(f.n_stale == 1 && g.unk_run[0] == 1 && g.unk_run[1] == 0, "us21_stale_by_ping_time");
    us_feed_stale(&f, &g, &C, 270000, true);
    CHECK(f.n_stale == 5, "us21_no_queue_all_unknown");

    /* 25. first item after a reset: no gap whatever its ping number; out-of-range sensor ignored */
    us_guard_reset(&g); us_feed_reset(&f, 0, 0);
    ITEM(2, US_K_FAR, 0.0f, 77, 77 * P + 30000);
    CHECK(f.n_gap == 0 && g.far_run[2] == 1, "us21_first_item_no_gap");
    CHECK(!us_feed_item(&f, &g, &C, 4, US_K_DIST, 5.0f, 0, 1, 0) && f.n_gap == 0, "us21_bad_index_ignored");
#undef ITEM

    /* ── Codex round 3 (Liam 15/11 'Sua, do, vong 4 sau') ─────────────────────────────────────────── */
#define FEED(i, kind, cm, t, n) us_feed_item(&f, &g, &C, (i), (kind), (cm), (int64_t)(t), (uint32_t)(n), \
                                             (int64_t)(t) + 30000)
    /* 26. US3-2: ping numbers wrap; ping 0 is a real ping, the lost ping 1 is still a gap */
    us_guard_reset(&g); us_feed_reset(&f, 0, 0);
    FEED(0, US_K_DIST, 20.0f, 1 * P, 0xFFFFFFFEu); FEED(0, US_K_DIST, 20.0f, 2 * P, 0xFFFFFFFFu);
    FEED(0, US_K_FAR, 0.0f, 3 * P, 0u); us_guard_intent(&g, &C, NONE);
    for (int n = 2; n <= 6; n++) { FEED(0, US_K_FAR, 0.0f, (n + 2) * P, n); us_guard_intent(&g, &C, NONE); }
    CHECK(g.locked[0] && f.n_gap == 1, "us32_wrap_gap_after_ping0");
    FEED(0, US_K_FAR, 0.0f, 9 * P, 7u); us_guard_intent(&g, &C, NONE);
    CHECK(!g.locked[0], "us32_six_far_after_wrap_gap_unlocks");

    /* 27. US3-1: negative age (item newer than the time given) is UNKNOWN */
    us_guard_reset(&g); us_feed_reset(&f, 0, 0);
    us_feed_item(&f, &g, &C, 1, US_K_FAR, 0.0f, 150000, 1, 100000);
    CHECK(f.n_old == 1 && g.far_run[1] == 0, "us31_negative_age_unknown");

    /* 28. US3-1: both cores stalled: consecutive ping numbers but 350 ms between the pings -> UNKNOWN first */
    us_guard_reset(&g); us_feed_reset(&f, 0, 0);
    FEED(0, US_K_DIST, 20.0f, 1 * P, 1); FEED(0, US_K_DIST, 20.0f, 2 * P, 2);
    for (int n = 3; n <= 7; n++) { FEED(0, US_K_FAR, 0.0f, n * P, n); us_guard_intent(&g, &C, NONE); }
    FEED(0, US_K_FAR, 0.0f, 7 * P + 350000, 8); us_guard_intent(&g, &C, NONE);
    CHECK(g.locked[0] && f.n_silent == 1 && f.n_gap == 0, "us31_silence_between_pings_cuts_far_run");

    /* 29. producer dead: UNKNOWN every 50 ms after 200 ms of silence, fault lock at about 0.7 s (was 2.3 s) */
    us_guard_reset(&g); us_feed_reset(&f, 0, 0);
    int64_t t_lock = -1;
    for (int64_t t = 10000; t <= 3000000 && t_lock < 0; t += 10000) {
        us_feed_stale(&f, &g, &C, t, false);
        if (g.locked[0]) t_lock = t;
    }
    CHECK(t_lock == 700000 && g.fault[0], "us3x_dead_producer_fault_lock_0_7s");

    /* 30. item pinged before the reset (SWB) is dropped; one pinged after is used */
    us_guard_reset(&g); us_feed_reset(&f, 1000000, 0);
    CHECK(!us_feed_item(&f, &g, &C, 0, US_K_FAR, 0.0f, 990000, 5, 1005000) && f.n_pre_reset == 1 &&
          g.far_run[0] == 0, "us3x_pre_reset_item_dropped");
    us_feed_item(&f, &g, &C, 0, US_K_FAR, 0.0f, 1010000, 6, 1040000);
    CHECK(g.far_run[0] == 1 && f.n_gap == 0, "us3x_post_reset_item_used");
#undef FEED

    printf("SUMMARY pass=%d fail=%d\n", n_pass, n_fail);
    return n_fail ? 1 : 0;
}
