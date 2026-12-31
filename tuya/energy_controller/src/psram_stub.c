/**
 * @file psram_stub.c
 * @brief Weak fallbacks for PSRAM TKL symbols when PSRAM support is disabled.
 *
 * The ESP32-S3 board selects ENABLE_EXT_RAM in TuyaOpen, so tal_cli
 * (cli_cmd.c) references tkl_system_psram_get_free_heap_size() even when
 * ESP-IDF's CONFIG_SPIRAM is turned off because the PSRAM chip failed to
 * initialize on this board. tkl_memory.c only defines the PSRAM TKL functions
 * when CONFIG_SPIRAM is enabled, which leaves an unresolved symbol at link
 * time. These weak definitions satisfy the linker without PSRAM and are
 * overridden by the strong definitions in tkl_memory.c if PSRAM is enabled
 * again later.
 *
 * @copyright Copyright (c) 2021-2026 Tuya Inc. All Rights Reserved.
 */

#include <stddef.h>

#if defined(ENABLE_EXT_RAM) && (ENABLE_EXT_RAM == 1)

#define PSRAM_STUB_ATTR __attribute__((weak))

PSRAM_STUB_ATTR void *tkl_system_psram_malloc(size_t size)
{
    (void)size;
    return NULL;
}

PSRAM_STUB_ATTR void tkl_system_psram_free(void *ptr)
{
    (void)ptr;
}

PSRAM_STUB_ATTR void *tkl_system_psram_calloc(size_t nitems, size_t size)
{
    (void)nitems;
    (void)size;
    return NULL;
}

PSRAM_STUB_ATTR void *tkl_system_psram_realloc(void *ptr, size_t size)
{
    (void)ptr;
    (void)size;
    return NULL;
}

PSRAM_STUB_ATTR int tkl_system_psram_get_free_heap_size(void)
{
    return 0;
}

#endif /* ENABLE_EXT_RAM */
