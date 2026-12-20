#include <stddef.h>
#include <stdint.h>

uint32_t SystemCoreClock = 96000000UL;

void *memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    uintptr_t align = (uintptr_t)d | (uintptr_t)s;
    if (n >= 16 && (align & 3U) == 0U) {
        uint32_t *dw = (uint32_t *)d;
        const uint32_t *sw = (const uint32_t *)s;
        while (n >= 32) {
            dw[0] = sw[0]; dw[1] = sw[1]; dw[2] = sw[2]; dw[3] = sw[3];
            dw[4] = sw[4]; dw[5] = sw[5]; dw[6] = sw[6]; dw[7] = sw[7];
            dw += 8;
            sw += 8;
            n  -= 32;
        }
        while (n >= 4) {
            *dw++ = *sw++;
            n -= 4;
        }
        d = (uint8_t *)dw;
        s = (const uint8_t *)sw;
    } else if (n >= 16 && (align & 1U) == 0U) {
        uint16_t *dh = (uint16_t *)d;
        const uint16_t *sh = (const uint16_t *)s;
        while (n >= 16) {
            dh[0] = sh[0]; dh[1] = sh[1]; dh[2] = sh[2]; dh[3] = sh[3];
            dh[4] = sh[4]; dh[5] = sh[5]; dh[6] = sh[6]; dh[7] = sh[7];
            dh += 8;
            sh += 8;
            n  -= 16;
        }
        d = (uint8_t *)dh;
        s = (const uint8_t *)sh;
    }
    while (n--) *d++ = *s++;
    return dst;
}

void *memset(void *dst, int c, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    while (n--) *d++ = (uint8_t)c;
    return dst;
}
