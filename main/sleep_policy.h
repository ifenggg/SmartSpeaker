#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

enum { WATCH_NONE = -1, WATCH_RESTORE = 3 };

// 只接受完整十进制字段。保留原始参数，回执可原样回显前导零。
static inline bool watch_numbered(const char *s, int *state, uint16_t *seq)
{
    if (strncmp(s, "$SLEEP,", 7) || s[7] < '0' || s[7] > '2' || s[8] != ',')
        return false;
    unsigned n = 0;
    const char *p = s + 9;
    for (; *p; ++p) {
        if (p - s >= 14 || *p < '0' || *p > '9') return false;
        n = n * 10 + (unsigned)(*p - '0');
    }
    if (!n || n > UINT16_MAX) return false;
    *state = s[7] - '0';
    *seq = (uint16_t)n;
    return true;
}

static inline int watch_command(const char *s)
{
    if (!strcmp(s, "$RESTORE")) return WATCH_RESTORE;
    if (strncmp(s, "$SLEEP", 6) || (s[6] != ',' && s[6] != '=') ||
        s[7] < '0' || s[7] > '2' || s[8]) return WATCH_NONE;
    return s[7] - '0';
}

// 手表只有一个待确认槽，产生新状态时替换旧指令。跨连接只保留最新一对，
// 不设超时。连接内额外缓存最近 16 对，容忍延迟到达的重复通知。
typedef struct {
    uint32_t keys[16];
    unsigned next;
} watch_history_t;

static inline uint32_t watch_key(int state, uint16_t seq)
{
    return ((uint32_t)state << 16) | seq;
}

static inline void watch_reconnect(watch_history_t *h)
{
    uint32_t last = h->keys[(h->next + 15) % 16];
    *h = (watch_history_t){ .keys = {last}, .next = 1 };
}

static inline bool watch_seen(const watch_history_t *h, int state, uint16_t seq)
{
    for (unsigned i = 0; i < 16; ++i)
        if (h->keys[i] == watch_key(state, seq)) return true;
    return false;
}

static inline void watch_remember(watch_history_t *h, int state, uint16_t seq)
{
    h->keys[h->next] = watch_key(state, seq);
    h->next = (h->next + 1) % 16;
}

// RESTORE discards older events. A later sleep event starts a new batch.
typedef struct {
    unsigned states;
    unsigned restores;
} watch_batch_t;

static inline void watch_add(watch_batch_t *batch, int event)
{
    if (event == WATCH_RESTORE) {
        batch->states = 0;
        ++batch->restores;
    } else if (event >= 0 && event <= 2) {
        batch->states |= 1u << event;
    }
}

static inline int watch_priority(watch_batch_t batch)
{
    if (batch.states & (1u << 2)) return 2;
    if (batch.states & (1u << 0)) return 0;
    if (batch.states & (1u << 1)) return 1;
    return WATCH_NONE;
}

static inline uint16_t watch_ramp(unsigned from, unsigned to, uint32_t elapsed, uint32_t duration)
{
    if (elapsed >= duration) return to;
    return (from * (duration - elapsed) + to * elapsed + duration / 2) / duration;
}
