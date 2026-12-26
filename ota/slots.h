#pragma once
#include <stdint.h>
#define SLOT_A 0x08003000u
#define SLOT_B 0x08011000u
#define CAPACITY 0xe000u
#define META_A 0x0801f000u
#define META_B 0x0801f400u
#define BOARD 0x3142444du
#define MAIL_CONFIRM 0x434f4e46u
#define MAIL_RESET 0x52535431u
#define MAIL_UPDATE 0x3141544fu
#define MAIL ((volatile uint32_t *)0x200117f0u)
#define PAGE 1024u
typedef struct {
    uint32_t board, addr, size, crc, generation, check, ready, attempt, confirmed;
} Header;
typedef struct {
    uint32_t addr, total, crc, offset, gen;
} Upload;
const void *getptr(uint32_t addr);
int erase_page(uint32_t addr);
int program(uint32_t addr, const void *data, unsigned n);
uint32_t check32(const void *data, unsigned n);
uint32_t choose(uint32_t confirm_addr);
int command_ab(const uint8_t *p, unsigned n, uint32_t reply[6]);
void reset_upload(void);
int boot_byte(uint8_t c, uint32_t now, uint8_t out[36]);
