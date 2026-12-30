#include "modbus_rtu/slave.h"

#include <poll.h>
#include <string.h>
#include <unistd.h>

#include "modbus_rtu/crc16.h"
#include "modbus_rtu/rtu.h"

void rtu_slave_init(rtu_slave *slave, uint8_t address) {
  memset(slave, 0, sizeof(*slave));
  slave->address = address;
  for (int i = 0; i < 256; ++i) {
    slave->holding[i] = (uint16_t)(i * 2);
    slave->input[i] = (uint16_t)(60000 + i);
  }
}

static void send_all(int fd, const uint8_t *data, size_t len) {
  size_t sent = 0;
  while (sent < len) {
    const ssize_t n = write(fd, data + sent, len - sent);
    if (n <= 0) return;
    sent += (size_t)n;
  }
}

int rtu_slave_serve_once(rtu_slave *slave, int fd, int timeout_ms) {
  uint8_t request[RTU_MAX_ADU];
  struct pollfd p;
  p.fd = fd;
  p.events = POLLIN;
  p.revents = 0;
  const int pr = poll(&p, 1, timeout_ms);
  if (pr <= 0) return 0;

  /* Read what is there. A serial frame arrives as one burst in practice, so a
   * single read is the frame; the CRC is what decides whether it was whole. */
  const ssize_t got = read(fd, request, sizeof(request));
  if (got < 4) return -1;
  const size_t request_len = (size_t)got;
  if (rtu_check_crc(request, request_len) != 0) return -1;
  if (request[0] != slave->address && request[0] != 0) return 0;

  uint8_t response[RTU_MAX_ADU];
  size_t response_len = 0;

  if (request[1] == RTU_READ_HOLDING || request[1] == RTU_READ_INPUT) {
    const uint16_t start = (uint16_t)((request[2] << 8) | request[3]);
    const uint16_t count = (uint16_t)((request[4] << 8) | request[5]);
    const uint16_t *table = request[1] == RTU_READ_HOLDING ? slave->holding : slave->input;
    if (count == 0 || count > 125 || (size_t)start + count > 256) {
      response[0] = slave->address;
      response[1] = (uint8_t)(request[1] | 0x80u);
      response[2] = 0x02; /* illegal data address */
      response_len = rtu_finish(response, 3);
      ++slave->exceptions;
    } else {
      response[0] = slave->address;
      response[1] = request[1];
      response[2] = (uint8_t)(count * 2);
      for (uint16_t i = 0; i < count; ++i) {
        response[3 + i * 2] = (uint8_t)(table[start + i] >> 8);
        response[4 + i * 2] = (uint8_t)(table[start + i] & 0xFF);
      }
      response_len = rtu_finish(response, (size_t)(3 + count * 2));
    }
  } else if (request[1] == RTU_WRITE_SINGLE) {
    const uint16_t address = (uint16_t)((request[2] << 8) | request[3]);
    const uint16_t value = (uint16_t)((request[4] << 8) | request[5]);
    if (address > 255) {
      response[0] = slave->address;
      response[1] = (uint8_t)(request[1] | 0x80u);
      response[2] = 0x02;
      response_len = rtu_finish(response, 3);
      ++slave->exceptions;
    } else {
      slave->holding[address] = value;
      memcpy(response, request, request_len); /* an echo, CRC included */
      response_len = request_len;
    }
  } else {
    response[0] = slave->address;
    response[1] = (uint8_t)(request[1] | 0x80u);
    response[2] = 0x01; /* illegal function */
    response_len = rtu_finish(response, 3);
    ++slave->exceptions;
  }

  send_all(fd, response, response_len);
  ++slave->served;
  return 1;
}
