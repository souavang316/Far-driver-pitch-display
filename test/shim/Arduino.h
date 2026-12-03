// Host shim for the SPOTTER fd_* files (test bench only)
#pragma once
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstdarg>
#include <vector>
#include <deque>
#include <string>
#include <algorithm>
extern uint32_t g_ms;
static inline uint32_t millis() { return g_ms; }
static inline void delay(uint32_t) {}
#ifndef constrain
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
#endif
struct HardwareSerial {
    std::deque<uint8_t> rx;            // controller -> dash
    std::vector<uint8_t> tx;           // dash -> controller
    int available() { return (int)rx.size(); }
    int read() { if (rx.empty()) return -1; int b = rx.front(); rx.pop_front(); return b; }
    size_t write(const uint8_t* d, size_t n) { tx.insert(tx.end(), d, d + n); return n; }
    int printf(const char*, ...) { return 0; }
    void println(const char* = "") {}
};
extern HardwareSerial Serial, Serial1;
