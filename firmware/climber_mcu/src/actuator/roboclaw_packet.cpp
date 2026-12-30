#include "roboclaw_packet.h"

#include <string.h>

#include "actuator_current_limit.h"
#include "actuator_voltage_limit.h"

namespace roboclaw_packet {

namespace {

inline bool isCancelled(const UartPort& port) {
    return port.cancelled != nullptr && port.cancelled(port.ctx);
}

inline void setError(Error* err, const char* reason, uint8_t received, uint8_t expected) {
    if (err != nullptr) {
        err->reason = reason;
        err->received = received;
        err->expected = expected;
    }
}

bool sendRawRequest(const UartPort& port, uint8_t address, uint8_t cmd,
                    uint8_t expected_total, Error* err) {
    if (isCancelled(port)) {
        setError(err, "cancelled", 0, expected_total);
        return false;
    }
    if (port.available_for_write(port.ctx) < 2) {
        setError(err, "TX full", 0, expected_total);
        return false;
    }
    if (!drainRx(port)) {
        setError(err, "stale RX backlog", 0, expected_total);
        return false;
    }
    const uint8_t request[2] = {address, cmd};
    if (isCancelled(port)) {
        setError(err, "cancelled", 0, expected_total);
        return false;
    }
    if (port.write_bytes(port.ctx, request, sizeof(request)) != sizeof(request)) {
        setError(err, "request incomplete", 0, expected_total);
        return false;
    }
    return true;
}

}  // namespace

bool drainRx(const UartPort& port, int max_bytes) {
    for (int i = 0; i < max_bytes && port.available(port.ctx) > 0; ++i) {
        (void)port.read_byte(port.ctx);
    }
    return port.available(port.ctx) <= 0;
}

bool readFixed(const UartPort& port, uint8_t address, uint8_t cmd,
               uint8_t expected_bytes, uint8_t* out, uint32_t timeout_us,
               Error* err) {
    static constexpr uint8_t kMaxPayload = 16;
    if (out == nullptr || expected_bytes > kMaxPayload) {
        setError(err, "invalid buffer", 0, 0);
        return false;
    }
    const uint8_t expected_total = uint8_t(expected_bytes + 2);
    if (!sendRawRequest(port, address, cmd, expected_total, err)) {
        return false;
    }
    const uint32_t began = port.now_us(port.ctx);
    uint8_t response[kMaxPayload + 2] = {};
    uint8_t received = 0;
    while (received < expected_total && uint32_t(port.now_us(port.ctx) - began) < timeout_us) {
        if (isCancelled(port)) {
            setError(err, "cancelled", received, expected_total);
            return false;
        }
        if (port.available(port.ctx) > 0) {
            response[received++] = uint8_t(port.read_byte(port.ctx));
        } else {
            port.wait_us(port.ctx);
        }
    }
    if (received != expected_total) {
        setError(err, "timeout", received, expected_total);
        return false;
    }
    uint16_t crc = crcByte(crcByte(0, address), cmd);
    for (uint8_t i = 0; i < expected_bytes; ++i) {
        crc = crcByte(crc, response[i]);
    }
    const uint16_t reply_crc = uint16_t(response[expected_bytes]) << 8 | response[expected_bytes + 1];
    if (crc != reply_crc) {
        setError(err, "CRC mismatch", received, expected_total);
        return false;
    }
    if (isCancelled(port)) {
        setError(err, "cancelled", received, expected_total);
        return false;
    }
    memcpy(out, response, expected_bytes);
    return true;
}

bool readCString(const UartPort& port, uint8_t address, uint8_t cmd,
                 char* out, size_t max_len, uint32_t timeout_us,
                 Error* err) {
    static constexpr size_t kMaxCString = 64;
    if (out == nullptr || max_len == 0 || max_len > kMaxCString) {
        setError(err, "invalid buffer", 0, 0);
        return false;
    }
    if (!sendRawRequest(port, address, cmd, uint8_t(max_len + 2), err)) {
        return false;
    }
    const uint32_t began = port.now_us(port.ctx);
    uint8_t response[kMaxCString + 2] = {};
    size_t received = 0;
    size_t end = 0;
    const size_t limit = max_len + 2;
    while (received < limit && uint32_t(port.now_us(port.ctx) - began) < timeout_us) {
        if (isCancelled(port)) {
            setError(err, "cancelled", uint8_t(received), uint8_t(limit));
            return false;
        }
        if (port.available(port.ctx) <= 0) {
            port.wait_us(port.ctx);
            continue;
        }
        response[received++] = uint8_t(port.read_byte(port.ctx));
        if (end == 0 && response[received - 1] == 0) {
            end = received;
        }
        if (end != 0 && received == end + 2) {
            break;
        }
    }
    if (end == 0 || end > max_len || received != end + 2) {
        setError(err, "timeout", uint8_t(received), uint8_t(end ? end + 2 : limit));
        return false;
    }
    uint16_t crc = crcByte(crcByte(0, address), cmd);
    for (size_t i = 0; i < end; ++i) {
        crc = crcByte(crc, response[i]);
    }
    const uint16_t reply_crc = uint16_t(response[end]) << 8 | response[end + 1];
    if (crc != reply_crc) {
        setError(err, "CRC mismatch", uint8_t(received), uint8_t(end + 2));
        return false;
    }
    if (isCancelled(port)) {
        setError(err, "cancelled", uint8_t(received), uint8_t(end + 2));
        return false;
    }
    memcpy(out, response, end);
    for (int i = int(end) - 2; i >= 0 && (out[i] == '\r' || out[i] == '\n'); --i) {
        out[i] = 0;
    }
    return true;
}

bool writeAck(const UartPort& port, uint8_t address, uint8_t cmd,
              const uint8_t* payload, size_t payload_len,
              uint32_t timeout_us, Error* err) {
    static constexpr size_t kMaxPayload = 16;
    if (payload_len > kMaxPayload || (payload_len > 0 && payload == nullptr)) {
        setError(err, "invalid payload", 0, 1);
        return false;
    }
    uint8_t packet[kMaxPayload + 4] = {};
    packet[0] = address;
    packet[1] = cmd;
    if (payload_len > 0) {
        memcpy(packet + 2, payload, payload_len);
    }
    const size_t body_len = payload_len + 2;
    const uint16_t crc = crc16(packet, body_len);
    packet[body_len] = uint8_t(crc >> 8);
    packet[body_len + 1] = uint8_t(crc);
    const size_t total_len = body_len + 2;

    if (port.available_for_write(port.ctx) < int(total_len)) {
        setError(err, "TX full", 0, 1);
        return false;
    }
    if (!drainRx(port)) {
        setError(err, "stale RX backlog", 0, 1);
        return false;
    }
    const uint32_t began = port.now_us(port.ctx);
    if (port.write_bytes(port.ctx, packet, total_len) != total_len) {
        setError(err, "write incomplete", 0, 1);
        return false;
    }
    while (uint32_t(port.now_us(port.ctx) - began) < timeout_us) {
        if (port.available(port.ctx) > 0) {
            const bool ack = port.read_byte(port.ctx) == 0xFF;
            if (!ack) {
                setError(err, "bad ACK", 1, 1);
            }
            return ack;
        }
        port.wait_us(port.ctx);
    }
    setError(err, "ACK timeout", 0, 1);
    return false;
}

bool writeCurrentLimit(const UartPort& port, uint8_t address, uint8_t channel,
                       uint32_t maximum_raw, uint32_t return_limit_raw,
                       uint32_t timeout_us) {
    if ((channel != 1 && channel != 2) || maximum_raw != actuator_current::TARGET_RAW) {
        return false;
    }
    uint8_t payload[8] = {};
    for (uint8_t i = 0; i < 4; ++i) {
        payload[i] = uint8_t(maximum_raw >> (24 - 8 * i));
        payload[4 + i] = uint8_t(return_limit_raw >> (24 - 8 * i));
    }
    return writeAck(port, address, uint8_t(channel == 1 ? 133 : 134),
                    payload, sizeof(payload), timeout_us);
}

bool writeVoltageLimit(const UartPort& port, uint8_t address,
                       uint16_t minimum_raw, uint16_t maximum_raw,
                       uint8_t offset, uint32_t timeout_us) {
    if (maximum_raw != actuator_voltage::TARGET_MAX_RAW || minimum_raw >= maximum_raw) {
        return false;
    }
    const uint8_t payload[5] = {
        uint8_t(minimum_raw >> 8),
        uint8_t(minimum_raw),
        uint8_t(maximum_raw >> 8),
        uint8_t(maximum_raw),
        offset,
    };
    return writeAck(port, address, 57, payload, sizeof(payload), timeout_us);
}

}  // namespace roboclaw_packet
