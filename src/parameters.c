/* Only an explicit, idle-board save writes flash. Each page is an independent
 * record. The final word is programmed after all data; the last good page stays intact. */
#include "calibration.h"
#include "protocol.h"
#include "slots.h"
#include <string.h>
#include <stddef.h>
#define FORMAT 0x314c4143u /* CAL1 */
typedef struct {
    uint32_t format, generation;
    CalParams params;
    uint32_t check;
} Record;
_Static_assert(sizeof(Record) == 76, "calibration record layout");
#ifdef IMU_TEST
extern const void *param_page(unsigned index);
extern int param_write(unsigned index, const void *data, unsigned length);
#else
#include "at32f402_405.h"
static const void *param_page(unsigned index) { return (const void *)(META_B + PAGE * (index + 1)); }
static int param_write(unsigned index, const void *data, unsigned length) {
    uint32_t addr = (uint32_t)param_page(index);
    flash_unlock();
    flash_flag_clear(FLASH_PRGMERR_FLAG | FLASH_EPPERR_FLAG);
    int ok = flash_sector_erase(addr) == FLASH_OPERATE_DONE;
    for (unsigned off = 0; ok && off < length; off += 4) {
        uint32_t word;
        memcpy(&word, (const uint8_t *)data + off, 4);
        ok = flash_word_program(addr + off, word) == FLASH_OPERATE_DONE &&
             *(const volatile uint32_t *)(addr + off) == word;
    }
    flash_lock();
    return ok;
}
#endif
static uint32_t checksum(const Record *p) {
    uint32_t c = crc16((const uint8_t *)p, offsetof(Record, check));
    return c | ((~c) << 16);
}
static unsigned select_page(Record *current) {
    unsigned latest = 1;
    memset(current, 0, sizeof(*current));
    for (unsigned i = 0; i < 2; i++) {
        Record r;
        memcpy(&r, param_page(i), sizeof(r));
        if (r.format == FORMAT && r.generation && !(r.params.flags & ~3u) && r.check == checksum(&r) &&
            r.generation > current->generation) {
            *current = r;
            latest = i;
        }
    }
    return latest;
}
uint32_t Cal_Load(void) {
    Record r;
    select_page(&r);
    if (r.generation)
        cal_params = r.params;
    return r.generation;
}
int Cal_Save(void) {
    Record r;
    unsigned dest = 1 - select_page(&r);
    if (!cal_params.flags || r.generation == 0xffffffffu)
        return 0;
    if (r.generation && !memcmp(&r.params, &cal_params, sizeof(cal_params)))
        return 1;
    r.format = FORMAT;
    r.generation++;
    r.params = cal_params;
    r.check = checksum(&r);
    return param_write(dest, &r, sizeof(r)) && !memcmp(&r, param_page(dest), sizeof(r));
}
