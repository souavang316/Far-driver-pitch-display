#pragma once
// test shim: ESP-IDF heap capabilities -> plain malloc
#include <cstdlib>
#define MALLOC_CAP_SPIRAM   (1 << 10)
#define MALLOC_CAP_8BIT     (1 << 2)
#define MALLOC_CAP_INTERNAL (1 << 11)
inline void* heap_caps_malloc(size_t n, unsigned) { return malloc(n); }
inline void* heap_caps_calloc(size_t n, size_t s, unsigned) { return calloc(n, s); }
