#ifndef CRC_H
#define CRC_H
#include <stddef.h>
#include <stdint.h>
uint16_t crc16_ccitt(const void *data, size_t n);      /* poly 0x1021, init 0xFFFF */
#endif
