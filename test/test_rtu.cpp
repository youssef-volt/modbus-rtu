#include <gtest/gtest.h>

#include <sys/socket.h>
#include <unistd.h>

#include <cstring>

extern "C" {
#include "modbus_rtu/crc16.h"
#include "modbus_rtu/rtu.h"
#include "modbus_rtu/slave.h"
}

namespace {

// The table and the bitwise implementation must agree on everything, which is
// what makes the table a cache rather than a second source of truth.
TEST(Crc, TableAgreesWithBitwiseOnEverySingleByte) {
  for (int b = 0; b < 256; ++b) {
    const uint8_t data[1] = {static_cast<uint8_t>(b)};
    EXPECT_EQ(modbus_crc16(data, 1), modbus_crc16_bitwise(data, 1)) << "byte " << b;
  }
}

TEST(Crc, TableAgreesWithBitwiseOnLongerFrames) {
  uint8_t frame[64];
  uint32_t state = 12345;
  for (int trial = 0; trial < 200; ++trial) {
    for (size_t i = 0; i < sizeof(frame); ++i) {
      state = state * 1103515245u + 12345u;
      frame[i] = static_cast<uint8_t>((state >> 16) & 0xFF);
    }
    const size_t len = (state % 60) + 3;
    EXPECT_EQ(modbus_crc16(frame, len), modbus_crc16_bitwise(frame, len)) << "trial " << trial;
  }
}

TEST(Crc, AppendingTheCrcMakesTheRemainderZero) {
  // The property every Modbus implementation relies on: a frame with its own
  // CRC appended has a CRC of zero.
  uint8_t frame[8];
  const size_t len = rtu_build_read(frame, 1, RTU_READ_HOLDING, 0, 10);
  EXPECT_EQ(modbus_crc16(frame, len), 0u);
  EXPECT_EQ(rtu_check_crc(frame, len), 0);
}

TEST(Frame, CrcGoesLowByteFirst) {
  uint8_t frame[8];
  const size_t len = rtu_build_read(frame, 1, RTU_READ_HOLDING, 0, 10);
  const uint16_t crc = modbus_crc16(frame, len - 2);
  EXPECT_EQ(frame[len - 2], static_cast<uint8_t>(crc & 0xFF));
  EXPECT_EQ(frame[len - 1], static_cast<uint8_t>(crc >> 8));
}

TEST(Frame, ACorruptedByteFailsTheCrc) {
  uint8_t frame[8];
  const size_t len = rtu_build_read(frame, 1, RTU_READ_HOLDING, 0, 10);
  frame[3] ^= 0x01;
  EXPECT_EQ(rtu_check_crc(frame, len), -1);
}

TEST(Frame, ResponseLengthFollowsTheRequest) {
  uint8_t frame[8];
  size_t len = rtu_build_read(frame, 1, RTU_READ_HOLDING, 0, 10);
  EXPECT_EQ(rtu_expected_response_len(frame, len), 25u);  // 5 + 2*10
  len = rtu_build_read(frame, 1, RTU_READ_INPUT, 0, 2);
  EXPECT_EQ(rtu_expected_response_len(frame, len), 9u);
  len = rtu_build_write_single(frame, 1, 10, 1234);
  EXPECT_EQ(rtu_expected_response_len(frame, len), 8u);
}

TEST(Frame, AZeroCountHasNoAnswer) {
  uint8_t frame[8];
  const size_t len = rtu_build_read(frame, 1, RTU_READ_HOLDING, 0, 0);
  EXPECT_EQ(rtu_expected_response_len(frame, len), 0u);
}

// A socketpair is a byte stream like a serial line, without needing a port.
struct Link {
  int client;
  int server;
  rtu_slave slave;
  Link() {
    int fds[2];
    EXPECT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, fds), 0);
    client = fds[0];
    server = fds[1];
    rtu_slave_init(&slave, 1);
  }
  ~Link() {
    close(client);
    close(server);
  }
};

TEST(Client, ReadsHoldingRegisters) {
  Link link;
  uint16_t values[4] = {0, 0, 0, 0};
  uint8_t request[8];
  const size_t request_len = rtu_build_read(request, 1, RTU_READ_HOLDING, 0, 4);
  ASSERT_EQ(write(link.client, request, request_len), static_cast<ssize_t>(request_len));
  ASSERT_EQ(rtu_slave_serve_once(&link.slave, link.server, 1000), 1);

  char err[256];
  ASSERT_EQ(rtu_read_registers(link.client, 1, RTU_READ_HOLDING, 0, 4, 1000, values, err, sizeof(err)), 0)
      << err;
  EXPECT_EQ(values[0], 0u);
  EXPECT_EQ(values[1], 2u);
  EXPECT_EQ(values[3], 6u);
}

TEST(Client, ReadsInputRegistersFromTheirOwnTable) {
  Link link;
  uint16_t values[2] = {0, 0};
  uint8_t request[8];
  const size_t request_len = rtu_build_read(request, 1, RTU_READ_INPUT, 0, 2);
  ASSERT_EQ(write(link.client, request, request_len), static_cast<ssize_t>(request_len));
  ASSERT_EQ(rtu_slave_serve_once(&link.slave, link.server, 1000), 1);

  char err[256];
  ASSERT_EQ(rtu_read_registers(link.client, 1, RTU_READ_INPUT, 0, 2, 1000, values, err, sizeof(err)), 0)
      << err;
  EXPECT_EQ(values[0], 60000u);
  EXPECT_EQ(values[1], 60001u);
}

TEST(Client, WriteIsEchoedAndLands) {
  Link link;
  uint8_t request[8];
  const size_t request_len = rtu_build_write_single(request, 1, 10, 1234);
  ASSERT_EQ(write(link.client, request, request_len), static_cast<ssize_t>(request_len));
  ASSERT_EQ(rtu_slave_serve_once(&link.slave, link.server, 1000), 1);

  char err[256];
  ASSERT_EQ(rtu_write_register(link.client, 1, 10, 1234, 1000, err, sizeof(err)), 0) << err;
  EXPECT_EQ(link.slave.holding[10], 1234u);
}

TEST(Client, AnOutOfRangeReadIsAnExceptionNotData) {
  Link link;
  uint8_t request[8];
  const size_t request_len = rtu_build_read(request, 1, RTU_READ_HOLDING, 250, 20);
  ASSERT_EQ(write(link.client, request, request_len), static_cast<ssize_t>(request_len));
  ASSERT_EQ(rtu_slave_serve_once(&link.slave, link.server, 1000), 1);

  uint16_t values[20];
  char err[256];
  EXPECT_EQ(rtu_read_registers(link.client, 1, RTU_READ_HOLDING, 250, 20, 1000, values, err, sizeof(err)),
            -1);
  EXPECT_NE(std::string(err).find("illegal data address"), std::string::npos) << err;
  EXPECT_EQ(link.slave.exceptions, 1u);
}

TEST(Slave, AFrameWithABadCrcIsNotAnswered) {
  Link link;
  uint8_t request[8];
  const size_t request_len = rtu_build_read(request, 1, RTU_READ_HOLDING, 0, 1);
  request[3] ^= 0xFF;  // corrupt the payload, leave the CRC stale
  ASSERT_EQ(write(link.client, request, request_len), static_cast<ssize_t>(request_len));
  EXPECT_EQ(rtu_slave_serve_once(&link.slave, link.server, 100), -1);
  EXPECT_EQ(link.slave.served, 0u);
}

TEST(Slave, ARequestForAnotherSlaveIsIgnored) {
  Link link;
  uint8_t request[8];
  const size_t request_len = rtu_build_read(request, 2, RTU_READ_HOLDING, 0, 1);
  ASSERT_EQ(write(link.client, request, request_len), static_cast<ssize_t>(request_len));
  EXPECT_EQ(rtu_slave_serve_once(&link.slave, link.server, 100), 0);
  EXPECT_EQ(link.slave.served, 0u);
}

TEST(Client, ASilentSlaveIsATimeout) {
  int fds[2];
  ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, fds), 0);
  uint16_t values[1];
  char err[256];
  EXPECT_EQ(rtu_read_registers(fds[0], 1, RTU_READ_HOLDING, 0, 1, 100, values, err, sizeof(err)), -1);
  EXPECT_NE(std::string(err).find("no answer"), std::string::npos) << err;
  close(fds[0]);
  close(fds[1]);
}

}  // namespace
