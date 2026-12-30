/* A Modbus RTU slave: the device the client is tested against, and the device
 * `modbus-rtu --simulate` talks to over a pseudo-terminal.
 */
#ifndef MODBUS_RTU_SLAVE_H
#define MODBUS_RTU_SLAVE_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
  uint16_t holding[256];
  uint16_t input[256];
  uint8_t address;
  unsigned served;
  unsigned exceptions;
} rtu_slave;

void rtu_slave_init(rtu_slave *slave, uint8_t address);

/* Read one request from `fd` and answer it. Returns 1 when a frame was served,
 * 0 when the read timed out, -1 on a bad frame (nothing is answered: a slave
 * must not answer a frame whose CRC it could not verify). */
int rtu_slave_serve_once(rtu_slave *slave, int fd, int timeout_ms);

#endif
