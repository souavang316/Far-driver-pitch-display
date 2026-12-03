# PlatformIO pre-build script: NimBLE host memory -> PSRAM (internal RAM only as fallback).
# The Arduino core's sdkconfig pins NimBLE to INTERNAL RAM, which left the dash with ~3.5 KB free
# once Bluetooth started. ESP-IDF officially supports NimBLE host memory in external RAM.
# Idempotent: re-applies after every library re-install.
Import("env")
import os, glob
MARK = "SPOTTER_PSRAM_PATCH"
for p in glob.glob(os.path.join(env.subst("$PROJECT_LIBDEPS_DIR"), "*", "NimBLE-Arduino", "src", "nimble", "esp_port", "port", "src", "exp_nimble_mem.c")):
    s = open(p).read()
    if MARK in s:
        continue
    s = s.replace("return heap_caps_malloc(size, MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);",
                  "return heap_caps_malloc_prefer(size, 2, MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT, MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT); /* " + MARK + " */", 1)
    s = s.replace("return heap_caps_calloc(n, size, MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);",
                  "return heap_caps_calloc_prefer(n, size, 2, MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT, MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT); /* " + MARK + " */", 1)
    if s.count(MARK) != 2:
        raise Exception("NimBLE PSRAM patch did not apply to " + p)
    open(p, "w").write(s)
    print("patched NimBLE host memory -> PSRAM:", p)
