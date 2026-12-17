#include "hub_store.h"
#include "hub_calibration.h"
#include "ch32v30x_flash.h"

/* The linker reserves this sector outside the application image. Never
 * erase it from the application, including after a torn first write. */
extern const volatile uint32_t __hub_cal_base[];
#define UID ((const volatile uint32_t *)0x1ffff7e8u)
#define COMMIT_V1 0x314c4143u
/* On CH32V30x, an erased half-word reads 0xE339, not 0xFFFF. */
#define ERASED_WORD 0xe339e339u
#define WORDS 16u
#define SLOTS (4096u / (WORDS * 4u))

typedef union {
    struct {
        uint32_t uid[3];
        HubCalibration cal;
        uint32_t crc, commit;
    } data;
    uint32_t word[WORDS];
} Record;
_Static_assert(sizeof(HubCalibration) == 44 && sizeof(Record) == 64, "calibration format");

static uint32_t checksum(const Record *rec)
{
    uint32_t crc = UINT32_MAX;
    for (unsigned i = 0; i < WORDS - 2u; ++i) {
        crc ^= rec->word[i];
        for (unsigned bit = 0; bit < 32; ++bit)
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xedb88320u : 0u);
    }
    return ~crc;
}

uint8_t HubStore_Load(HubCalibration *cal)
{
    for (unsigned i = 0; i < SLOTS; ++i) {
        const volatile uint32_t *src = &__hub_cal_base[i * WORDS];
        if (src[WORDS - 1u] != COMMIT_V1) continue;
        Record rec;
        for (unsigned j = 0; j < WORDS; ++j) rec.word[j] = src[j];
        if (rec.data.uid[0] != UID[0] || rec.data.uid[1] != UID[1] ||
            rec.data.uid[2] != UID[2] || rec.data.crc != checksum(&rec) ||
            !HubCalibrationValid(&rec.data.cal)) continue;
        *cal = rec.data.cal;
        return 1;
    }
    return 0;
}

uint8_t HubStore_Save(const HubCalibration *cal)
{
    if (!HubCalibrationValid(cal)) return 0;
    Record rec;
    for (unsigned i = 0; i < 3; ++i) rec.data.uid[i] = UID[i];
    rec.data.cal = *cal;
    rec.data.crc = checksum(&rec);
    rec.data.commit = COMMIT_V1;
    for (unsigned i = 0; i < SLOTS; ++i) {
        const volatile uint32_t *dst = &__hub_cal_base[i * WORDS];
        unsigned j = 0;
        while (j < WORDS && dst[j] == ERASED_WORD) ++j;
        if (j != WORDS) continue;

        /* Program and read back each word, leaving the commit marker last. */
        FLASH_Unlock();
        FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_WRPRTERR);
        for (j = 0; j < WORDS; ++j) {
            if (rec.word[j] != ERASED_WORD &&
                FLASH_ProgramWord((uint32_t)&dst[j], rec.word[j]) != FLASH_COMPLETE) break;
            if (dst[j] != rec.word[j]) break;
        }
        FLASH_Lock();
        return j == WORDS;
    }
    return 0;
}
