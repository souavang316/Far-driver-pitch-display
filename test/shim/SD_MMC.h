#pragma once
#define FILE_WRITE "w"
#define FILE_READ "r"
struct File {
    bool ok = true;
    explicit operator bool() const { return ok; }
    int printf(const char*, ...) { return 0; }
    void println(const char* = "") {}
    void close() {}
};
struct SdShim { bool mkdir(const char*) { return true; } File open(const char*, const char*) { return File(); } };
extern SdShim SD_MMC;
