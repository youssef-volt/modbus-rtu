# A serial tool, so the image needs nothing at run time beyond libc.
FROM ros:jazzy-ros-base AS build

RUN apt-get update \
 && apt-get install -y --no-install-recommends cmake g++ make git ca-certificates \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /src
COPY CMakeLists.txt ./
COPY include ./include
COPY src ./src
COPY cmd ./cmd
COPY test ./test

RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
 && cmake --build build -j"$(nproc)" \
 && cd build && ctest --output-on-failure

FROM ros:jazzy-ros-base
COPY --from=build /src/build/modbus-rtu /usr/local/bin/modbus-rtu
ENTRYPOINT ["/usr/local/bin/modbus-rtu"]
