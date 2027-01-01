#include <stdint.h>

/*
 * FMX-DF Bare-Metal RV32IC Microbenchmark Suite
 * Pure integer / shift / branch / memory workload (zero libgcc mul/div deps):
 *   1. Insertion sort on 16-element array (memory + branch intensive)
 *   2. Bitwise CRC32 (IEEE 802.3 polynomial 0xEDB88320) over sorted bytes
 *   3. 4-tap shift-add FIR filter accumulation
 * Returns deterministic 32-bit checksum written to TOHOST (0x0000FFF0).
 */

static uint32_t crc32_update(uint32_t crc, uint8_t data) {
    crc ^= (uint32_t)data;
    for (int b = 0; b < 8; b++) {
        uint32_t mask = -(crc & 1u);
        crc = (crc >> 1) ^ (0xEDB88320u & mask);
    }
    return crc;
}

uint32_t fmx_bench_main(void) {
    int32_t arr[16] = {
        42, -7, 19, 0, 128, -64, 33, 15,
        -1, 99, 7, 256, -128, 64, 11, 3
    };

    /* 1. Insertion sort */
    for (int i = 1; i < 16; i++) {
        int32_t key = arr[i];
        int j = i - 1;
        while (j >= 0 && arr[j] > key) {
            arr[j + 1] = arr[j];
            j--;
        }
        arr[j + 1] = key;
    }

    /* 2. Shift-add 4-tap FIR filter (weights: 1, 2, 4, 1) */
    uint32_t fir_acc = 0u;
    for (int i = 0; i < 13; i++) {
        int32_t y = arr[i] + (arr[i + 1] << 1) + (arr[i + 2] << 2) + arr[i + 3];
        fir_acc += (uint32_t)y;
    }

    /* 3. CRC32 over sorted array bytes + FIR accumulator */
    uint32_t crc = 0xFFFFFFFFu;
    for (int i = 0; i < 16; i++) {
        uint32_t v = (uint32_t)arr[i];
        crc = crc32_update(crc, (uint8_t)(v & 0xFFu));
        crc = crc32_update(crc, (uint8_t)((v >> 8) & 0xFFu));
    }
    crc = crc32_update(crc, (uint8_t)(fir_acc & 0xFFu));
    crc = crc32_update(crc, (uint8_t)((fir_acc >> 8) & 0xFFu));
    crc = crc32_update(crc, (uint8_t)((fir_acc >> 16) & 0xFFu));
    crc = crc32_update(crc, (uint8_t)((fir_acc >> 24) & 0xFFu));

    return ~crc;
}
