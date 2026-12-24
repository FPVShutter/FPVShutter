#pragma once
#include <deque>
struct SB { std::deque<uint8_t> q; size_t cap; };
using StreamBufferHandle_t = SB *;
inline SB *xStreamBufferCreate(size_t n, size_t) { return new SB{{}, n}; }
inline size_t xStreamBufferSend(SB *s, const void *d, size_t n, uint32_t) {
    size_t i = 0; for (; i < n && s->q.size() < s->cap; i++) s->q.push_back(((const uint8_t *)d)[i]); return i; }
inline size_t xStreamBufferReceive(SB *s, void *d, size_t n, uint32_t) {
    size_t i = 0; for (; i < n && !s->q.empty(); i++) { ((uint8_t *)d)[i] = s->q.front(); s->q.pop_front(); } return i; }
