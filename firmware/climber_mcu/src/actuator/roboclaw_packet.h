#pragma once

#include <stddef.h>
#include <stdint.h>

namespace roboclaw_packet {

// Hardware-agnostic UART framing seam.
// ESP32 firmware wires this to RoboSerial + micros() + Serial cancellation.
// Host tests wire this to an in-memory fake UART with deterministic time.
struct UartPort {
    int (*available_for_write)(void* ctx);
    int (*available)(void* ctx);
    int (*read_byte)(void* ctx);
    size_t (*write_bytes)(void* ctx, const uint8_t* data, size_t len);
    uint32_t (*now_us)(void* ctx);
    void (*wait_us)(void* ctx);
    bool (*cancelled)(void* ctx);  // optional (may be nullptr)
    void* ctx;
};

struct Error {
    const char* reason = "";
    uint8_t received = 0;
    uint8_t expected = 0;
};

inline uint16_t crcByte(uint16_t crc, uint8_t byte) {
    crc ^= uint16_t(byte) << 8;
    for (uint8_t i = 0; i < 8; ++i) {
        crc = (crc & 0x8000) ? uint16_t((crc << 1) ^ 0x1021) : uint16_t(crc << 1);
    }
    return crc;
}

inline uint16_t crc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc = crcByte(crc, data[i]);
    }
    return crc;
}

// Discards up to max_bytes stale bytes from the RX buffer.
// Returns true if the buffer is completely empty afterwards.
bool drainRx(const UartPort& port, int max_bytes = 64);

// Framed read with stale-RX drain, fixed microsecond deadline, and CRC-16 check.
// Expects `expected_bytes` payload bytes followed by a 2-byte big-endian CRC-16.
bool readFixed(const UartPort& port, uint8_t address, uint8_t cmd,
               uint8_t expected_bytes, uint8_t* out, uint32_t timeout_us,
               Error* err = nullptr);

// Framed NUL-terminated string read (e.g. CMD 21 firmware version) with CRC-16 check.
// `max_len` includes the trailing NUL byte. Strips trailing CR/LF characters.
bool readCString(const UartPort& port, uint8_t address, uint8_t cmd,
                 char* out, size_t max_len, uint32_t timeout_us,
                 Error* err = nullptr);

// Framed write with CRC-16 trailer, stale-RX drain, and strict 0xFF ACK deadline.
// Does not consume USB input; callers check cancellation externally when needed.
bool writeAck(const UartPort& port, uint8_t address, uint8_t cmd,
              const uint8_t* payload, size_t payload_len,
              uint32_t timeout_us, Error* err = nullptr);

// Allowlisted M1/M2 current-limit writer (CMD 133/134).
// Preserves the raw second word (regen/min) bit-for-bit. No NVM operation.
bool writeCurrentLimit(const UartPort& port, uint8_t address, uint8_t channel,
                       uint32_t maximum_raw, uint32_t return_limit_raw,
                       uint32_t timeout_us = 12000);

// Allowlisted main battery voltage-limit writer (CMD 57).
// Includes the original minimum and automatic-voltage-offset byte. No NVM operation.
bool writeVoltageLimit(const UartPort& port, uint8_t address,
                       uint16_t minimum_raw, uint16_t maximum_raw,
                       uint8_t offset, uint32_t timeout_us = 12000);

}  // namespace roboclaw_packet
