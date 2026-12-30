#include "modbus_rtu/crc16.h"

uint16_t modbus_crc16_bitwise(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)data[i];
    for (int bit = 0; bit < 8; ++bit) {
      if (crc & 1u) {
        crc = (uint16_t)((crc >> 1) ^ 0xA001u);
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

static uint16_t table[256];
static int table_ready = 0;

static void build_table(void) {
  for (int i = 0; i < 256; ++i) {
    uint16_t crc = (uint16_t)i;
    for (int bit = 0; bit < 8; ++bit) {
      if (crc & 1u) {
        crc = (uint16_t)((crc >> 1) ^ 0xA001u);
      } else {
        crc >>= 1;
      }
    }
    table[i] = crc;
  }
  table_ready = 1;
}

uint16_t modbus_crc16(const uint8_t *data, size_t len) {
  if (!table_ready) build_table();
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc = (uint16_t)((crc >> 8) ^ table[(crc ^ data[i]) & 0xFFu]);
  }
  return crc;
}
