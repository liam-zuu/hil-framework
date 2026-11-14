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

    printf("SUMMARY pass=%d fail=%d\n", n_pass, n_fail);
    return n_fail ? 1 : 0;
}
