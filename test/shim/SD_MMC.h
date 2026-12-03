#pragma once
#define FILE_WRITE "w"
#define FILE_READ "r"
struct File {
    bool ok = true;
    explicit operator bool() const { return ok; }
    int printf(const char*, ...) { return 0; }
    void println(const char* = "") {}
    int available() { return 0; }
    size_t readBytesUntil(char, char*, size_t) { return 0; }
    size_t write(const uint8_t*, size_t n) { return n; }
    void close() {}
};
struct SdShim { bool mkdir(const char*) { return true; } File open(const char*, const char*) { return File(); }
                bool remove(const char*) { return true; } bool rename(const char*, const char*) { return true; } };
extern SdShim SD_MMC;
