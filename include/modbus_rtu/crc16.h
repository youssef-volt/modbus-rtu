/* Modbus RTU's CRC-16: polynomial 0xA001 reflected, initial value 0xFFFF,
 * transmitted low byte first.
 *
 * Two implementations live here on purpose. The table one is what the wire
 * path uses; the bitwise one is what the tests compare it against, so a typo in
 * the table is a failing test rather than a frame every device rejects.
 */
#ifndef MODBUS_RTU_CRC16_H
#define MODBUS_RTU_CRC16_H

#include <stddef.h>
#include <stdint.h>

uint16_t modbus_crc16(const uint8_t *data, size_t len);
uint16_t modbus_crc16_bitwise(const uint8_t *data, size_t len);

#endif
