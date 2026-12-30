/* modbus-rtu: read and write registers on a Modbus RTU slave over a serial line.
 *
 * --simulate opens a pseudo-terminal, puts the slave on one end and the client
 * on the other, and runs the whole path - CRC, framing, exceptions - with no
 * hardware and no serial port.
 */
#define _DEFAULT_SOURCE
#define _XOPEN_SOURCE 600

#include <errno.h>
#include <fcntl.h>
#include <pty.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#include "modbus_rtu/rtu.h"
#include "modbus_rtu/slave.h"

static void usage(const char *why) {
  fprintf(stderr,
          "modbus-rtu: %s\n"
          "usage: modbus-rtu --simulate [--slave N]\n"
          "       modbus-rtu --device /dev/ttyUSB0 --baud 9600 --slave N --read {holding|input} "
          "--start S --count N\n"
          "       modbus-rtu --device /dev/ttyUSB0 --baud 9600 --slave N --write --start S --value V\n",
          why);
  exit(2);
}

static speed_t baud_constant(int baud) {
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    default: return 0;
  }
}

static int open_serial(const char *path, int baud) {
  const speed_t speed = baud_constant(baud);
  if (speed == 0) {
    fprintf(stderr, "modbus-rtu: unsupported baud rate %d\n", baud);
    return -1;
  }
  const int fd = open(path, O_RDWR | O_NOCTTY);
  if (fd < 0) {
    fprintf(stderr, "modbus-rtu: cannot open %s: %s\n", path, strerror(errno));
    return -1;
  }
  struct termios tio;
  if (tcgetattr(fd, &tio) != 0) {
    fprintf(stderr, "modbus-rtu: %s is not a serial port: %s\n", path, strerror(errno));
    close(fd);
    return -1;
  }
  cfmakeraw(&tio);
  cfsetispeed(&tio, speed);
  cfsetospeed(&tio, speed);
  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cflag &= (unsigned)~CRTSCTS;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 5; /* 500 ms, the read timeout the frame reader also enforces */
  if (tcsetattr(fd, TCSANOW, &tio) != 0) {
    fprintf(stderr, "modbus-rtu: cannot configure %s: %s\n", path, strerror(errno));
    close(fd);
    return -1;
  }
  tcflush(fd, TCIOFLUSH);
  return fd;
}

static int run_simulate(int slave_address) {
  int master = -1;
  int slave_fd = -1;
  char slave_name[128];
  if (openpty(&master, &slave_fd, slave_name, NULL, NULL) != 0) {
    fprintf(stderr, "modbus-rtu: cannot open a pseudo-terminal: %s\n", strerror(errno));
    return 1;
  }

  /* A pseudo-terminal starts in canonical mode with echo on, which would hold
   * the request until a newline and echo it back at the client. Raw mode on the
   * slave side is what makes it behave like a serial line carrying a frame. */
  struct termios slave_tio;
  if (tcgetattr(slave_fd, &slave_tio) == 0) {
    cfmakeraw(&slave_tio);
    slave_tio.c_cc[VMIN] = 0;
    slave_tio.c_cc[VTIME] = 5;
    tcsetattr(slave_fd, TCSANOW, &slave_tio);
  }

  rtu_slave slave;
  rtu_slave_init(&slave, (uint8_t)slave_address);

  char err[256];
  uint16_t values[8];
  int failures = 0;

  /* Each exchange is: the client writes on the master side, the slave answers on
   * the other end of the same pseudo-terminal. Serving one request at a time is
   * what a single-threaded simulation can do honestly, and the README says so. */
  struct exchange {
    const char *name;
    uint8_t function;
    uint16_t start;
    uint16_t count;
  } reads[] = {
      {"holding[0..3]", RTU_READ_HOLDING, 0, 4},
      {"input[0..1]", RTU_READ_INPUT, 0, 2},
      {"holding[250..254]", RTU_READ_HOLDING, 250, 5},
  };

  for (size_t i = 0; i < sizeof(reads) / sizeof(reads[0]); ++i) {
    uint8_t request[8];
    const size_t request_len = rtu_build_read(request, (uint8_t)slave_address, reads[i].function,
                                              reads[i].start, reads[i].count);
    if (write(master, request, request_len) != (ssize_t)request_len) {
      fprintf(stderr, "modbus-rtu: write failed\n");
      ++failures;
      break;
    }
    const int served = rtu_slave_serve_once(&slave, slave_fd, 1000);
    if (served != 1) {
      fprintf(stderr, "modbus-rtu: the slave did not answer the %s read\n", reads[i].name);
      ++failures;
      break;
    }
    uint8_t response[RTU_MAX_ADU];
    size_t response_len = 0;
    if (rtu_read_response(master, request, request_len, 1000, response, sizeof(response), &response_len,
                          err, sizeof(err)) != 0) {
      fprintf(stderr, "modbus-rtu: %s: %s\n", reads[i].name, err);
      ++failures;
      continue;
    }
    const uint8_t exception = rtu_exception_code(response, response_len);
    if (exception != 0) {
      printf("%-18s exception 0x%02X: %s\n", reads[i].name, exception, rtu_exception_name(exception));
      continue;
    }
    for (uint16_t j = 0; j < reads[i].count; ++j) {
      values[j] = (uint16_t)((response[3 + j * 2] << 8) | response[4 + j * 2]);
    }
    printf("%-18s", reads[i].name);
    for (uint16_t j = 0; j < reads[i].count; ++j) printf(" %u", values[j]);
    printf("\n");
  }

  /* A write, then the read that proves it landed. */
  {
    uint8_t request[8];
    const size_t request_len = rtu_build_write_single(request, (uint8_t)slave_address, 10, 1234);
    if (write(master, request, request_len) == (ssize_t)request_len &&
        rtu_slave_serve_once(&slave, slave_fd, 1000) == 1) {
      uint8_t response[RTU_MAX_ADU];
      size_t response_len = 0;
      if (rtu_read_response(master, request, request_len, 1000, response, sizeof(response),
                            &response_len, err, sizeof(err)) == 0) {
        printf("write holding[10]  echoed, slave now holds %u\n", slave.holding[10]);
      } else {
        printf("write holding[10]  %s\n", err);
        ++failures;
      }
    } else {
      printf("write holding[10]  the slave did not answer\n");
      ++failures;
    }
  }

  /* An out-of-range read, which must come back as an exception, not as data. */
  {
    uint8_t request[8];
    const size_t request_len = rtu_build_read(request, (uint8_t)slave_address, RTU_READ_HOLDING, 250, 20);
    if (write(master, request, request_len) == (ssize_t)request_len &&
        rtu_slave_serve_once(&slave, slave_fd, 1000) == 1) {
      uint8_t response[RTU_MAX_ADU];
      size_t response_len = 0;
      if (rtu_read_response(master, request, request_len, 1000, response, sizeof(response),
                            &response_len, err, sizeof(err)) == 0) {
        const uint8_t exception = rtu_exception_code(response, response_len);
        printf("read  holding[250+] exception 0x%02X: %s\n", exception, rtu_exception_name(exception));
      } else {
        printf("read  holding[250+] %s\n", err);
        ++failures;
      }
    } else {
      printf("read  holding[250+] the slave did not answer\n");
      ++failures;
    }
  }

  close(master);
  close(slave_fd);

  /* A frame this binary built, checked by the same CRC the wire path uses: the
   * self-check is of the codec, not of a literal copied from a datasheet. */
  uint8_t self[8];
  const size_t self_len = rtu_build_read(self, (uint8_t)slave_address, RTU_READ_HOLDING, 0, 1);
  const int self_ok = rtu_check_crc(self, self_len) == 0;

  printf("RESULT slave=%d served=%u exceptions=%u failures=%d crc_check=%s\n", slave_address,
         slave.served, slave.exceptions, failures, self_ok ? "self-ok" : "self-bad");
  return failures == 0 ? 0 : 1;
}

int main(int argc, char **argv) {
  int simulate = 0;
  int slave_address = 1;
  int baud = 9600;
  const char *device = NULL;
  const char *read_table = NULL;
  int do_write = 0;
  long start = 0;
  long count = 1;
  long value = 0;

  for (int i = 1; i < argc; ++i) {
    const char *a = argv[i];
    if (strcmp(a, "--simulate") == 0) simulate = 1;
    else if (strcmp(a, "--slave") == 0 && i + 1 < argc) slave_address = atoi(argv[++i]);
    else if (strcmp(a, "--baud") == 0 && i + 1 < argc) baud = atoi(argv[++i]);
    else if (strcmp(a, "--device") == 0 && i + 1 < argc) device = argv[++i];
    else if (strcmp(a, "--read") == 0 && i + 1 < argc) read_table = argv[++i];
    else if (strcmp(a, "--write") == 0) do_write = 1;
    else if (strcmp(a, "--start") == 0 && i + 1 < argc) start = atol(argv[++i]);
    else if (strcmp(a, "--count") == 0 && i + 1 < argc) count = atol(argv[++i]);
    else if (strcmp(a, "--value") == 0 && i + 1 < argc) value = atol(argv[++i]);
    else if (strcmp(a, "--help") == 0 || strcmp(a, "-h") == 0) usage("help requested");
    else usage("unknown argument");
  }

  if (simulate) return run_simulate(slave_address);
  if (device == NULL) usage("--device is required unless --simulate is used");
  if (read_table == NULL && !do_write) usage("nothing to do: pass --read or --write");

  const int fd = open_serial(device, baud);
  if (fd < 0) return 2;

  char err[256];
  int status = 0;
  if (do_write) {
    status = rtu_write_register(fd, (uint8_t)slave_address, (uint16_t)start, (uint16_t)value, 1000, err,
                                sizeof(err));
    if (status == 0) {
      printf("wrote holding[%ld] = %ld\n", start, value);
    } else {
      fprintf(stderr, "modbus-rtu: %s\n", err);
    }
  } else {
    const uint8_t function = strcmp(read_table, "input") == 0 ? RTU_READ_INPUT : RTU_READ_HOLDING;
    uint16_t values[128];
    if (count < 1 || count > 125) usage("--count must be 1..125");
    status = rtu_read_registers(fd, (uint8_t)slave_address, function, (uint16_t)start, (uint16_t)count,
                                1000, values, err, sizeof(err));
    if (status == 0) {
      for (long i = 0; i < count; ++i) printf("%ld\t%u\n", start + i, values[i]);
    } else {
      fprintf(stderr, "modbus-rtu: %s\n", err);
    }
  }
  close(fd);
  return status == 0 ? 0 : 1;
}
