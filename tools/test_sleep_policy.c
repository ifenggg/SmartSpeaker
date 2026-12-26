// gcc -std=c11 -Wall -Werror tools/test_sleep_policy.c -o build/test_sleep_policy
#include <assert.h>
#include <stdio.h>
#include "../main/health.h"
#include "../main/sleep_policy.h"

int main(void)
{
    int state;
    uint16_t seq;
    assert(watch_numbered("$SLEEP,2,17", &state, &seq) && state == 2 && seq == 17);
    assert(watch_numbered("$SLEEP,1,65535", &state, &seq) && state == 1 && seq == 65535);
    assert(watch_numbered("$SLEEP,0,00001", &state, &seq) && state == 0 && seq == 1);
    const char *bad[] = {"$SLEEP,1,0", "$SLEEP,3,12", "$SLEEP,1,65536",
                         "$SLEEP,2,", "$SLEEP,1,-2", "$SLEEP,1,17x", "$SLEEP,1,2,3",
                         "$SLEEP,1", "$DATA,HR=70,SLEEP=2,17"};
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i)
        assert(!watch_numbered(bad[i], &state, &seq));
    assert(watch_command("$DATA,HR=70,SPO2=0,STEP=123,ST=0.5,SLEEP=2") == WATCH_NONE);
    assert(watch_command("$SLEEP,2") == 2);
    assert(watch_command("$SLEEP=1") == 1);
    assert(watch_command("$SLEEP,") == WATCH_NONE);
    assert(watch_command("$SLEEP,2x") == WATCH_NONE);
    assert(watch_command("$RESTORE") == WATCH_RESTORE);
    assert(watch_command("$RESTORE,0") == WATCH_NONE);
    watch_history_t h = {0};
    watch_remember(&h, 2, 1);
    watch_remember(&h, 2, 17);
    assert(watch_seen(&h, 2, 17) && !watch_seen(&h, 1, 17));
    assert(watch_seen(&h, 2, 1));
    watch_reconnect(&h);
    watch_reconnect(&h);
    assert(watch_seen(&h, 2, 17) && !watch_seen(&h, 2, 1));
    watch_remember(&h, 2, 1);
    watch_reconnect(&h);
    assert(watch_seen(&h, 2, 1));
    for (unsigned i = 2; i <= 65535; ++i) watch_remember(&h, 2, i);
    assert(!watch_seen(&h, 2, 1) && watch_seen(&h, 2, 65535));
    for (int a = 0; a < 3; ++a) {
        for (int b = 0; b < 3; ++b) {
            for (int c = 0; c < 3; ++c) {
                watch_batch_t batch = {0};
                assert(watch_priority(batch) == WATCH_NONE);
                watch_add(&batch, a);
                watch_add(&batch, b);
                watch_add(&batch, c);
                int expected = a == 2 || b == 2 || c == 2 ? 2 : (a && b && c ? 1 : 0);
                assert(watch_priority(batch) == expected);
                watch_add(&batch, WATCH_RESTORE);
                watch_add(&batch, WATCH_RESTORE);
                assert(batch.restores == 2 && watch_priority(batch) == WATCH_NONE);
                watch_add(&batch, 1);
                assert(watch_priority(batch) == 1);
            }
        }
    }
    for (unsigned i = 0; i <= 10; ++i)
        assert(watch_ramp(1000, HEALTH_DIM_FLOOR_PERMILLE, 1000*i,
                          HEALTH_DIM_DOWN_MS) == 1000 - 80*i);
    assert(watch_ramp(200, 1000, 3000, HEALTH_DIM_UP_MS) == 1000);
    assert(watch_ramp(600, 1000, 9999, HEALTH_DIM_UP_MS) == 1000);
    puts("PASS: standalone frames, 27 priority batches, restore ordering, fade");
}
