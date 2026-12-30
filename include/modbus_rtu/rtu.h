/* Modbus RTU framing and a small client, over any byte stream.
 *
 * RTU is the serial sibling of the Modbus TCP in `modbus-poll`, and it differs
 * in the two places that matter: the frame carries a CRC instead of a length
 * field, so the reader has to know how long the answer is from the function
 * code, and a frame is delimited by silence on the wire rather than by a header.
 */
#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stddef.h>
#include <stdint.h>

#define RTU_MAX_ADU 256

/* Function codes this tool speaks. */
#define RTU_READ_HOLDING 0x03
#define RTU_READ_INPUT 0x04
#define RTU_WRITE_SINGLE 0x06
#define RTU_WRITE_MULTIPLE 0x10

/* Append the CRC to a frame whose payload is already in `frame`, and return the
 * new length. The CRC goes low byte first, which is the opposite of every other
 * 16-bit field in Modbus. */
size_t rtu_finish(uint8_t *frame, size_t payload_len);

/* 0 when the CRC matches, -1 otherwise. */
int rtu_check_crc(const uint8_t *frame, size_t len);

size_t rtu_build_read(uint8_t *frame, uint8_t slave, uint8_t function, uint16_t start, uint16_t count);
size_t rtu_build_write_single(uint8_t *frame, uint8_t slave, uint16_t address, uint16_t value);

/* How many bytes the answer to a request will be, or 0 when the request cannot
 * be answered. An exception answer is always 5 bytes: slave, function | 0x80,
 * code, CRC. */
size_t rtu_expected_response_len(const uint8_t *request, size_t request_len);

/* Read one answer from `fd` for the request already sent. Returns 0 on success,
 * -1 with `err` filled on timeout, short frame, bad CRC or an exception. */
int rtu_read_response(int fd, const uint8_t *request, size_t request_len, int timeout_ms,
                      uint8_t *response, size_t response_cap, size_t *response_len, char *err,
                      size_t err_cap);

/* Read `count` registers with function 3 or 4 into `out`. */
int rtu_read_registers(int fd, uint8_t slave, uint8_t function, uint16_t start, uint16_t count,
                       int timeout_ms, uint16_t *out, char *err, size_t err_cap);

/* Write one register with function 6. */
int rtu_write_register(int fd, uint8_t slave, uint16_t address, uint16_t value, int timeout_ms,
                       char *err, size_t err_cap);

/* The exception code in an answer, or 0 when the answer is not an exception. */
uint8_t rtu_exception_code(const uint8_t *response, size_t response_len);

const char *rtu_exception_name(uint8_t code);

#endif
