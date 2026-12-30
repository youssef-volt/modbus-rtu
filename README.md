# modbus-rtu

Read and write registers on a Modbus RTU slave over a serial line, in C99 with no dependencies beyond
libc.

```bash
docker build -t modbus-rtu .
docker run --rm modbus-rtu --simulate

./modbus-rtu --device /dev/ttyUSB0 --baud 9600 --slave 1 --read holding --start 0 --count 4
./modbus-rtu --device /dev/ttyUSB0 --baud 9600 --slave 1 --write --start 10 --value 1234
```

```
holding[0..3]      0 2 4 6
input[0..1]        60000 60001
holding[250..254]  500 502 504 506 508
write holding[10]  echoed, slave now holds 1234
read  holding[250+] exception 0x02: illegal data address
RESULT slave=1 served=5 exceptions=1 failures=0 crc_check=self-ok
```

## Why this exists next to `modbus-poll`

`modbus-poll` speaks Modbus TCP, where the frame carries a length field and the transport handles
delivery. RTU is the serial sibling and it is harder in the two places that matter: the frame carries a
CRC instead of a length, so the reader has to know from the function code how long the answer will be,
and there is no length field to check the CRC against, so a dropped byte is a silent misread unless the
CRC catches it. This repository is that half of the protocol, in C, with the timing and framing
problems written down instead of assumed.

It also has a slave, so the client is tested against something that answers.

## What it speaks

| Function | Code | Direction |
| --- | --- | --- |
| Read Holding Registers | 3 | read |
| Read Input Registers | 4 | read |
| Write Single Register | 6 | write |

Anything else comes back from the slave as `illegal function` (0x01) and is reported as an exception
with its name, not as data.

## The three things RTU gets wrong

**The CRC goes low byte first.** Every other 16-bit field in Modbus is big-endian; the CRC is not. The
codec is checked two ways: a table-driven implementation against a bitwise one over 200 pseudo-random
frames, and the property that a frame with its own CRC appended has a CRC of zero. A typo in the table
is a failing test rather than a frame every device rejects.

**The answer's length is not in the answer.** A read of *n* registers answers with 5 + 2*n bytes; an
exception answers with 5. The reader takes the first five bytes, decides from the function code's top
bit which of those it is looking at, and only then reads the rest. Getting this wrong is how a client
ends up blocking on bytes that will never come.

**A slave must not answer a frame it cannot verify.** A frame with a bad CRC, or one addressed to
another slave, is dropped without a reply, which is what the tests assert.

## Why the bus is a pseudo-terminal

`--simulate` opens a pseudo-terminal, puts the slave on one end and the client on the other, in raw
mode so it behaves like a serial line carrying a frame rather than a terminal waiting for a newline.
That means the whole path - CRC, framing, exception handling, the write echo - runs in CI with no
serial port and no hardware. The tests use a socketpair for the same reason: a byte stream is a byte
stream.

What this cannot show is the timing: RTU delimits frames by 3.5 character times of silence, and a
pseudo-terminal has neither baud rate nor inter-frame silence. The code does not enforce it, and the
Limits section says so.

## Build and test

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
cd build && ctest --output-on-failure
```

The tests cover the CRC table against the bitwise implementation on every single byte and on 200
pseudo-random frames, the zero-remainder property, the CRC's byte order, a corrupted payload failing
the CRC, the expected answer length for each function code, a zero count having no answer, reads of
holding and input registers, a write being echoed and landing, an out-of-range read raising exactly one
`illegal data address`, a bad-CRC frame going unanswered, a frame for another slave being ignored, and
a silent slave timing out.

## Limits

- **3.5-character inter-frame timing is not enforced.** A real RTU bus delimits frames by silence; this
  reader relies on the request's expected answer length and the CRC instead. On a busy or noisy line
  that is not equivalent.
- **No RS-485 direction control.** A half-duplex adapter needs RTS toggling around the frame; this tool
  writes and reads on a full-duplex file descriptor and leaves that to the kernel driver.
- **Write Multiple Registers (16) is built but not wired to the CLI.** The frame builder exists; the
  command line writes one register at a time.
- **No broadcast, no diagnostics, no file records.** Slave address 0 is not used by the client, and
  function codes 7, 8, 11, 12, 15, 17, 20-24 are not implemented.
- **One slave per invocation.** No scanning of addresses 1..247.
- **The slave is a test double.** It serves one request at a time, holds two 256-register tables, and
  is not hardened. It is not a device to put on a bus.
- **Nothing here has been run on real hardware.** The evidence is the test suite and the `--simulate`
  run in CI over a pseudo-terminal.

## Licence

MIT. See [LICENSE](LICENSE).
