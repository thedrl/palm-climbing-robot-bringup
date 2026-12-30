#include <cassert>
#include <deque>
#include <iostream>
#include <string.h>
#include <vector>

#include "actuator_current_limit.h"
#include "actuator_safety.h"
#include "actuator_voltage_limit.h"
#include "roboclaw_packet.h"

struct FakeUart {
    std::deque<uint8_t> rx;
    std::vector<std::vector<uint8_t>> writes;
    int tx_room = 64;
    uint32_t now_us = 0;
    int cancel_after_waits = -1;
    int waits = 0;
    bool cancelled = false;
    bool partial_write = false;
    bool bad_ack = false;
    bool corrupt_crc = false;
    bool truncate = false;
    bool silent = false;
    bool send_version = false;

    void enqueueCrcReply(uint8_t addr, uint8_t cmd, const std::vector<uint8_t>& payload) {
        uint16_t crc = roboclaw_packet::crcByte(roboclaw_packet::crcByte(0, addr), cmd);
        for (uint8_t b : payload) {
            rx.push_back(b);
            crc = roboclaw_packet::crcByte(crc, b);
        }
        if (corrupt_crc) crc ^= 1;
        rx.push_back(uint8_t(crc >> 8));
        if (!truncate) {
            rx.push_back(uint8_t(crc));
        }
    }

    roboclaw_packet::UartPort port() {
        return roboclaw_packet::UartPort{
            [](void* ctx) { return static_cast<FakeUart*>(ctx)->tx_room; },
            [](void* ctx) { return int(static_cast<FakeUart*>(ctx)->rx.size()); },
            [](void* ctx) {
                auto* self = static_cast<FakeUart*>(ctx);
                if (self->rx.empty()) return -1;
                const int b = self->rx.front();
                self->rx.pop_front();
                return b;
            },
            [](void* ctx, const uint8_t* data, size_t len) -> size_t {
                auto* self = static_cast<FakeUart*>(ctx);
                self->writes.emplace_back(data, data + len);
                if (self->partial_write) return len - 1;
                if (len == 2 && !self->silent) {
                    if (self->send_version) {
                        const char* v = "USB Roboclaw 2x7A v4.4.8\r\n";
                        std::vector<uint8_t> payload(v, v + strlen(v) + 1);
                        self->enqueueCrcReply(data[0], data[1], payload);
                    } else if (data[1] == 48) {
                        self->enqueueCrcReply(data[0], data[1], {0x01, 0x02, 0x03, 0x04});
                    }
                } else if (len > 2 && !self->silent) {
                    self->rx.push_back(self->bad_ack ? 0x00 : 0xFF);
                }
                return len;
            },
            [](void* ctx) { return static_cast<FakeUart*>(ctx)->now_us; },
            [](void* ctx) {
                auto* self = static_cast<FakeUart*>(ctx);
                self->now_us += 50;
                ++self->waits;
                if (self->cancel_after_waits >= 0 && self->waits >= self->cancel_after_waits) {
                    self->cancelled = true;
                }
            },
            [](void* ctx) { return static_cast<FakeUart*>(ctx)->cancelled; },
            this,
        };
    }
};

int main() {
    int checks = 0;

    // 1. CRC-16 self-consistency + golden CRC-16/XMODEM vector ("123456789" -> 0x31C3)
    {
        const uint8_t vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
        assert(roboclaw_packet::crc16(vec, sizeof(vec)) == 0x31C3);
        const uint8_t sample[] = {0x80, 0x5E, 0xE2, 0x2E, 0xAB, 0x7A};
        uint16_t step = 0;
        for (uint8_t b : sample) step = roboclaw_packet::crcByte(step, b);
        assert(step == roboclaw_packet::crc16(sample, sizeof(sample)));
        ++checks;
    }

    // 2. readFixed succeeds and drains stale RX first
    {
        FakeUart uart;
        uart.rx.push_back(0xAA);
        uart.rx.push_back(0xBB);
        uint8_t out[4] = {};
        roboclaw_packet::Error err;
        assert(roboclaw_packet::readFixed(uart.port(), 0x80, 48, 4, out, 12000, &err));
        assert(out[0] == 0x01 && out[1] == 0x02 && out[2] == 0x03 && out[3] == 0x04);
        ++checks;
    }

    // 3. Stale RX backlog (>64 bytes) fails cleanly without sending
    {
        FakeUart uart;
        for (int i = 0; i < 65; ++i) uart.rx.push_back(0x55);
        uint8_t out[4] = {};
        roboclaw_packet::Error err;
        assert(!roboclaw_packet::readFixed(uart.port(), 0x80, 48, 4, out, 12000, &err));
        assert(strcmp(err.reason, "stale RX backlog") == 0);
        assert(uart.writes.empty());
        ++checks;
    }

    // 4. CRC mismatch rejected
    {
        FakeUart uart;
        uart.corrupt_crc = true;
        uint8_t out[4] = {};
        roboclaw_packet::Error err;
        assert(!roboclaw_packet::readFixed(uart.port(), 0x80, 48, 4, out, 12000, &err));
        assert(strcmp(err.reason, "CRC mismatch") == 0);
        ++checks;
    }

    // 5. Explicit 12 ms vs 30 ms deadlines respected
    {
        FakeUart uart12;
        uart12.silent = true;
        uint8_t out[4] = {};
        roboclaw_packet::Error err;
        assert(!roboclaw_packet::readFixed(uart12.port(), 0x80, 48, 4, out, 12000, &err));
        assert(uart12.now_us == 12000);
        assert(strcmp(err.reason, "timeout") == 0);
        ++checks;

        FakeUart uart30;
        uart30.silent = true;
        assert(!roboclaw_packet::readFixed(uart30.port(), 0x80, 48, 4, out, 30000, &err));
        assert(uart30.now_us == 30000);
        assert(strcmp(err.reason, "timeout") == 0);
        ++checks;
    }

    // 6. Pre-send cancellation & mid-read cancellation
    {
        FakeUart uart;
        uart.cancelled = true;
        uint8_t out[4] = {};
        roboclaw_packet::Error err;
        assert(!roboclaw_packet::readFixed(uart.port(), 0x80, 48, 4, out, 12000, &err));
        assert(strcmp(err.reason, "cancelled") == 0);
        assert(uart.writes.empty());
        ++checks;

        FakeUart mid;
        mid.silent = true;
        mid.cancel_after_waits = 3;
        assert(!roboclaw_packet::readFixed(mid.port(), 0x80, 48, 4, out, 12000, &err));
        assert(strcmp(err.reason, "cancelled") == 0);
        assert(mid.writes.size() == 1);
        assert(mid.waits == 3);
        ++checks;
    }

    // 7. readCString strips CR/LF, rejects CRC mismatch/truncation, and enforces 50 ms deadline
    {
        FakeUart uart;
        uart.send_version = true;
        char text[49] = {};
        assert(roboclaw_packet::readCString(uart.port(), 0x80, 21, text, sizeof(text), 50000));
        assert(strcmp(text, "USB Roboclaw 2x7A v4.4.8") == 0);
        ++checks;

        FakeUart silent;
        silent.silent = true;
        roboclaw_packet::Error err;
        assert(!roboclaw_packet::readCString(silent.port(), 0x80, 21, text, sizeof(text), 50000, &err));
        assert(silent.now_us == 50000);
        assert(strcmp(err.reason, "timeout") == 0);
        ++checks;

        FakeUart bad_crc;
        bad_crc.send_version = true;
        bad_crc.corrupt_crc = true;
        assert(!roboclaw_packet::readCString(bad_crc.port(), 0x80, 21, text, sizeof(text), 50000, &err));
        assert(strcmp(err.reason, "CRC mismatch") == 0);
        ++checks;

        FakeUart trunc;
        trunc.send_version = true;
        trunc.truncate = true;
        assert(!roboclaw_packet::readCString(trunc.port(), 0x80, 21, text, sizeof(text), 50000, &err));
        assert(strcmp(err.reason, "timeout") == 0);
        ++checks;
    }

    // 8. writeAck handles TX full, partial write, and ACK timeout
    {
        const uint8_t payload[2] = {0x01, 0x02};
        roboclaw_packet::Error err;

        FakeUart full;
        full.tx_room = 1;
        assert(!roboclaw_packet::writeAck(full.port(), 0x80, 57, payload, sizeof(payload), 12000, &err));
        assert(strcmp(err.reason, "TX full") == 0);
        ++checks;

        FakeUart partial;
        partial.partial_write = true;
        assert(!roboclaw_packet::writeAck(partial.port(), 0x80, 57, payload, sizeof(payload), 12000, &err));
        assert(strcmp(err.reason, "write incomplete") == 0);
        ++checks;

        FakeUart timeout;
        timeout.silent = true;
        assert(!roboclaw_packet::writeAck(timeout.port(), 0x80, 57, payload, sizeof(payload), 12000, &err));
        assert(timeout.now_us == 12000);
        assert(strcmp(err.reason, "ACK timeout") == 0);
        ++checks;
    }

    // 9. writeCurrentLimit allowlist + raw regen word preserved + ACK check
    {
        FakeUart uart;
        assert(!roboclaw_packet::writeCurrentLimit(uart.port(), 0x80, 3, actuator_current::TARGET_RAW, 0));
        assert(!roboclaw_packet::writeCurrentLimit(uart.port(), 0x80, 1, actuator_current::TARGET_RAW - 1, 0));
        assert(uart.writes.empty());
        const uint32_t regen = 0xDEADBEEFU;
        assert(roboclaw_packet::writeCurrentLimit(uart.port(), 0x80, 1, actuator_current::TARGET_RAW, regen));
        assert(uart.writes.size() == 1 && uart.writes[0].size() == 12);
        assert(uart.writes[0][1] == 133);
        assert(uart.writes[0][6] == 0xDE && uart.writes[0][7] == 0xAD &&
               uart.writes[0][8] == 0xBE && uart.writes[0][9] == 0xEF);
        ++checks;

        FakeUart bad;
        bad.bad_ack = true;
        assert(!roboclaw_packet::writeCurrentLimit(bad.port(), 0x80, 2, actuator_current::TARGET_RAW, regen));
        ++checks;
    }

    // 10. writeVoltageLimit allowlist + packet layout + bad ACK
    {
        FakeUart uart;
        assert(!roboclaw_packet::writeVoltageLimit(uart.port(), 0x80, 60, actuator_voltage::TARGET_MAX_RAW + 1, 20));
        assert(!roboclaw_packet::writeVoltageLimit(uart.port(), 0x80, actuator_voltage::TARGET_MAX_RAW, actuator_voltage::TARGET_MAX_RAW, 20));
        assert(uart.writes.empty());
        assert(roboclaw_packet::writeVoltageLimit(uart.port(), 0x80, 59, actuator_voltage::TARGET_MAX_RAW, 20));
        assert(uart.writes.size() == 1 && uart.writes[0].size() == 9);
        assert(uart.writes[0][1] == 57 && uart.writes[0][6] == 20);
        ++checks;

        FakeUart bad;
        bad.bad_ack = true;
        assert(!roboclaw_packet::writeVoltageLimit(bad.port(), 0x80, 59, actuator_voltage::TARGET_MAX_RAW, 20));
        ++checks;
    }

    // 11. actuator_safety::classifyCommand (replaces brittle string-grep assertions)
    {
        const auto save = actuator_safety::classifyCommand("act current save");
        assert(!save.touches_actuator && !save.normal_manual && !save.explicit_stop);
        const auto cfg = actuator_safety::classifyCommand("act config");
        assert(!cfg.touches_actuator && !cfg.normal_manual && !cfg.explicit_stop);
        const auto fwd = actuator_safety::classifyCommand("act fwd");
        assert(fwd.touches_actuator && fwd.normal_manual && !fwd.explicit_stop);
        const auto center = actuator_safety::classifyCommand("act center");
        assert(center.touches_actuator && !center.normal_manual && !center.explicit_stop);
        const auto stop = actuator_safety::classifyCommand("act stop");
        assert(stop.touches_actuator && !stop.normal_manual && stop.explicit_stop);
        const auto estop = actuator_safety::classifyCommand("estop");
        assert(!estop.touches_actuator && !estop.normal_manual && estop.explicit_stop);
        ++checks;
    }

    // 12. persistenceFailureReason covers all error states
    {
        assert(strcmp(actuator_safety::persistenceFailureReason(actuator_persistence::Result::PRECONDITION), "unknown") != 0);
        assert(strcmp(actuator_safety::persistenceFailureReason(actuator_persistence::Result::CANCELLED), "unknown") != 0);
        assert(strcmp(actuator_safety::persistenceFailureReason(actuator_persistence::Result::CURRENT_NOT_PREPARED), "unknown") != 0);
        ++checks;
    }

    std::cout << "PASS " << checks << " roboclaw_packet + actuator_safety checks\n";
}
