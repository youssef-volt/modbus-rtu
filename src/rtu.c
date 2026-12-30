#include "modbus_rtu/rtu.h"

#include <errno.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "modbus_rtu/crc16.h"

size_t rtu_finish(uint8_t *frame, size_t payload_len) {
  const uint16_t crc = modbus_crc16(frame, payload_len);
  /* Low byte first. Every other 16-bit field in Modbus is big-endian, which is
   * exactly why this one gets written backwards. */
  frame[payload_len] = (uint8_t)(crc & 0xFFu);
  frame[payload_len + 1] = (uint8_t)((crc >> 8) & 0xFFu);
  return payload_len + 2;
}

int rtu_check_crc(const uint8_t *frame, size_t len) {
  if (len < 3) return -1;
  const uint16_t want = (uint16_t)(frame[len - 2] | ((uint16_t)frame[len - 1] << 8));
  return modbus_crc16(frame, len - 2) == want ? 0 : -1;
}

size_t rtu_build_read(uint8_t *frame, uint8_t slave, uint8_t function, uint16_t start, uint16_t count) {
  frame[0] = slave;
  frame[1] = function;
  frame[2] = (uint8_t)(start >> 8);
  frame[3] = (uint8_t)(start & 0xFF);
  frame[4] = (uint8_t)(count >> 8);
  frame[5] = (uint8_t)(count & 0xFF);
  return rtu_finish(frame, 6);
}

size_t rtu_build_write_single(uint8_t *frame, uint8_t slave, uint16_t address, uint16_t value) {
  frame[0] = slave;
  frame[1] = RTU_WRITE_SINGLE;
  frame[2] = (uint8_t)(address >> 8);
  frame[3] = (uint8_t)(address & 0xFF);
  frame[4] = (uint8_t)(value >> 8);
  frame[5] = (uint8_t)(value & 0xFF);
  return rtu_finish(frame, 6);
}

size_t rtu_expected_response_len(const uint8_t *request, size_t request_len) {
  if (request_len < 4) return 0;
  switch (request[1]) {
    case RTU_READ_HOLDING:
    case RTU_READ_INPUT: {
      const uint16_t count = (uint16_t)((request[4] << 8) | request[5]);
      if (count == 0 || count > 125) return 0;
      return (size_t)(5 + count * 2); /* slave, function, byte count, data, CRC */
    }
    case RTU_WRITE_SINGLE:
    case RTU_WRITE_MULTIPLE:
      return 8; /* an echo of the request, which is the same length */
    default:
      return 0;
  }
}

static int read_exact(int fd, uint8_t *buffer, size_t want, int timeout_ms) {
  size_t got = 0;
  while (got < want) {
    struct pollfd p;
    p.fd = fd;
    p.events = POLLIN;
    p.revents = 0;
    const int pr = poll(&p, 1, timeout_ms);
    if (pr == 0) return -1;
    if (pr < 0) {
      if (errno == EINTR) continue;
      return -1;
    }
    const ssize_t n = read(fd, buffer + got, want - got);
    if (n <= 0) return -1;
    got += (size_t)n;
  }
  return 0;
}

uint8_t rtu_exception_code(const uint8_t *response, size_t response_len) {
  if (response_len < 5) return 0;
  if ((response[1] & 0x80u) == 0) return 0;
  return response[2];
}

const char *rtu_exception_name(uint8_t code) {
  switch (code) {
    case 0x01: return "illegal function";
    case 0x02: return "illegal data address";
    case 0x03: return "illegal data value";
    case 0x04: return "slave device failure";
    case 0x05: return "acknowledge";
    case 0x06: return "slave device busy";
    default: return "unknown exception";
  }
}

int rtu_read_response(int fd, const uint8_t *request, size_t request_len, int timeout_ms,
                      uint8_t *response, size_t response_cap, size_t *response_len, char *err,
                      size_t err_cap) {
  /* The first five bytes are enough to tell an exception from data: an
   * exception answer is always five bytes. */
  uint8_t head[5];
  if (read_exact(fd, head, 5, timeout_ms) != 0) {
    snprintf(err, err_cap, "no answer within %d ms", timeout_ms);
    return -1;
  }
  if (head[0] != request[0]) {
    snprintf(err, err_cap, "answered slave %u, asked %u", head[0], request[0]);
    return -1;
  }
  size_t total = 5;
  if ((head[1] & 0x80u) == 0) {
    const size_t want = rtu_expected_response_len(request, request_len);
    if (want == 0) {
      snprintf(err, err_cap, "cannot tell how long the answer should be");
      return -1;
    }
    total = want;
    if (total > response_cap) {
      snprintf(err, err_cap, "answer of %zu bytes does not fit", total);
      return -1;
    }
    memcpy(response, head, 5);
    if (total > 5 && read_exact(fd, response + 5, total - 5, timeout_ms) != 0) {
      snprintf(err, err_cap, "answer stopped after 5 of %zu bytes", total);
      return -1;
    }
  } else {
    memcpy(response, head, 5);
  }
  if (rtu_check_crc(response, total) != 0) {
    snprintf(err, err_cap, "bad CRC");
    return -1;
  }
  *response_len = total;
  return 0;
}

int rtu_read_registers(int fd, uint8_t slave, uint8_t function, uint16_t start, uint16_t count,
                       int timeout_ms, uint16_t *out, char *err, size_t err_cap) {
  uint8_t request[8];
  const size_t request_len = rtu_build_read(request, slave, function, start, count);
  if (write(fd, request, request_len) != (ssize_t)request_len) {
    snprintf(err, err_cap, "write failed: %s", strerror(errno));
    return -1;
  }
  uint8_t response[RTU_MAX_ADU];
  size_t response_len = 0;
  if (rtu_read_response(fd, request, request_len, timeout_ms, response, sizeof(response), &response_len,
                        err, err_cap) != 0) {
    return -1;
  }
  const uint8_t exception = rtu_exception_code(response, response_len);
  if (exception != 0) {
    snprintf(err, err_cap, "exception 0x%02X: %s", exception, rtu_exception_name(exception));
    return -1;
  }
  if (response[2] != count * 2) {
    snprintf(err, err_cap, "byte count %u does not match %u registers", response[2], count);
    return -1;
  }
  for (uint16_t i = 0; i < count; ++i) {
    out[i] = (uint16_t)((response[3 + i * 2] << 8) | response[4 + i * 2]);
  }
  return 0;
}

int rtu_write_register(int fd, uint8_t slave, uint16_t address, uint16_t value, int timeout_ms,
                       char *err, size_t err_cap) {
  uint8_t request[8];
  const size_t request_len = rtu_build_write_single(request, slave, address, value);
  if (write(fd, request, request_len) != (ssize_t)request_len) {
    snprintf(err, err_cap, "write failed: %s", strerror(errno));
    return -1;
  }
  uint8_t response[RTU_MAX_ADU];
  size_t response_len = 0;
  if (rtu_read_response(fd, request, request_len, timeout_ms, response, sizeof(response), &response_len,
                        err, err_cap) != 0) {
    return -1;
  }
  const uint8_t exception = rtu_exception_code(response, response_len);
  if (exception != 0) {
    snprintf(err, err_cap, "exception 0x%02X: %s", exception, rtu_exception_name(exception));
    return -1;
  }
  if (response_len != request_len || memcmp(response, request, request_len) != 0) {
    snprintf(err, err_cap, "the answer does not echo the request");
    return -1;
  }
  return 0;
}
