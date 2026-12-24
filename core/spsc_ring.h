#ifndef OWT_SPSC_RING_H
#define OWT_SPSC_RING_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#if defined(__ARM_ARCH) && !defined(OWT_HOST_BUILD)
  #define OWT_DMB() __asm__ volatile("dmb" ::: "memory")
#else
  #define OWT_DMB() __atomic_thread_fence(__ATOMIC_SEQ_CST)
#endif

typedef struct {
    uint8_t *buf;
    uint32_t mask; /* capacity - 1, capacity MUST be power of two */
    volatile uint32_t head;
    volatile uint32_t tail;
    volatile uint32_t dropped;
} owt_spsc_ring_t;

static inline void owt_ring_init(owt_spsc_ring_t *r, uint8_t *storage, uint32_t cap_pow2) {
    r->buf = storage;
    r->mask = cap_pow2 - 1U;
    r->head = 0U;
    r->tail = 0U;
    r->dropped = 0U;
}

static inline uint32_t owt_ring_used(const owt_spsc_ring_t *r) {
    return (r->head - r->tail);
}

static inline uint32_t owt_ring_free(const owt_spsc_ring_t *r) {
    return (r->mask + 1U) - (r->head - r->tail);
}

static inline bool owt_ring_push(owt_spsc_ring_t *r, uint8_t b) {
    uint32_t h = r->head;
    uint32_t t = r->tail;
    if ((h - t) > r->mask) {
        r->dropped++;
        return false;
    }
    r->buf[h & r->mask] = b;
    OWT_DMB();
    r->head = h + 1U;
    return true;
}

static inline uint32_t owt_ring_write(owt_spsc_ring_t *r, const uint8_t *src, uint32_t len) {
    uint32_t written = 0U;
    uint32_t h = r->head;
    uint32_t t = r->tail;
    uint32_t cap = r->mask + 1U;
    uint32_t avail = cap - (h - t);
    uint32_t n = (len < avail) ? len : avail;
    for (uint32_t i = 0; i < n; i++) {
        r->buf[(h + i) & r->mask] = src[i];
    }
    if (n > 0U) {
        OWT_DMB();
        r->head = h + n;
        written = n;
    }
    if (n < len) {
        r->dropped += (len - n);
    }
    return written;
}

static inline bool owt_ring_pop(owt_spsc_ring_t *r, uint8_t *out) {
    uint32_t t = r->tail;
    uint32_t h = r->head;
    if (h == t) {
        return false;
    }
    OWT_DMB();
    *out = r->buf[t & r->mask];
    OWT_DMB();
    r->tail = t + 1U;
    return true;
}

static inline uint32_t owt_ring_read(owt_spsc_ring_t *r, uint8_t *dst, uint32_t max_len) {
    uint32_t t = r->tail;
    uint32_t h = r->head;
    uint32_t avail = h - t;
    uint32_t n = (max_len < avail) ? max_len : avail;
    if (n == 0U) {
        return 0U;
    }
    OWT_DMB();
    for (uint32_t i = 0; i < n; i++) {
        dst[i] = r->buf[(t + i) & r->mask];
    }
    OWT_DMB();
    r->tail = t + n;
    return n;
}

#endif /* OWT_SPSC_RING_H */
