#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>

namespace odrive_sdo {

constexpr uint16_t COMMIT_ENDPOINT = 13;

// CurrentMap/TuningMap must stay plain C++11 aggregates (no default member
// initializers): ESP32 PlatformIO builds with GCC 8 / -std=gnu++11 and the
// release tables below are brace-initialized. Value-initialize with `= {}`.
struct CurrentMap {
    uint16_t soft;
    uint16_t hard;
};

struct TuningMap {
    uint16_t vel_gain;
    uint16_t vel_integrator_gain;
    uint16_t vel_integrator_limit;
    uint16_t vel_limit_tolerance;
    uint16_t vel_ramp_rate;
    uint16_t spinout_mech_thresh;
    uint16_t spinout_elec_thresh;
    uint16_t dc_undervoltage;
    uint16_t dc_overvoltage;
    uint16_t dc_max_pos_current;
    uint16_t dc_max_neg_current;
    uint16_t brake_resistor_enable;
    uint16_t comm_offset_valid;
    uint16_t rs485_status;
};

struct Endpoints {
    uint8_t revision = 0;
    CurrentMap current = {};
    uint16_t startup_first = 0;
    TuningMap tuning = {};
};

inline bool supportedVersion(uint8_t protocol, uint8_t hw_major, uint8_t hw_minor,
                             uint8_t hw_variant, uint8_t major, uint8_t minor,
                             uint8_t revision, uint8_t unreleased) {
    return protocol == 2 && hw_major == 5 && hw_minor == 2 && hw_variant == 0 &&
           major == 0 && minor == 6 && (revision == 11 || revision == 12) &&
           unreleased == 0;
}

// Verified ODrive S1 0.6.11/-1 and 0.6.12/-1 endpoint IDs (see persistence/endpoint-evidence.json).
// Gated by full version + commit hash because CANSimple Get_Version omits patch suffixes.
inline bool resolveEndpoints(uint8_t protocol, uint8_t hw_major, uint8_t hw_minor,
                             uint8_t hw_variant, uint8_t major, uint8_t minor,
                             uint8_t revision, uint8_t unreleased,
                             uint32_t commit, Endpoints& out) {
    out = {};
    if (!supportedVersion(protocol, hw_major, hw_minor, hw_variant,
                          major, minor, revision, unreleased)) {
        return false;
    }
    struct Release {
        uint8_t revision;
        uint32_t commit;
        CurrentMap current;
        uint16_t startup_first;
        TuningMap tuning;
    };
    static constexpr CurrentMap CURRENT_0611 = {305, 306};
    static constexpr TuningMap TUNING_0611 = {
        371, 372, 373, 375, 376, 390, 391,
        161, 162, 163, 164, 195, 458, 601,
    };
    static constexpr CurrentMap CURRENT_0612 = {325, 326};
    static constexpr TuningMap TUNING_0612 = {
        392, 393, 394, 397, 398, 412, 413,
        166, 167, 168, 169, 212, 480, 629,
    };
    static constexpr Release RELEASES[] = {
        {11, 0xc063d552u, CURRENT_0611, 219, TUNING_0611},
        {11, 0xb3c4cf45u, CURRENT_0611, 219, TUNING_0611},
        {12, 0xd92a33feu, CURRENT_0612, 238, TUNING_0612},
        {12, 0x5de70d7bu, CURRENT_0612, 238, TUNING_0612},
    };
    for (const auto& rel : RELEASES) {
        if (rel.revision == revision && rel.commit == commit) {
            out.revision = rel.revision;
            out.current = rel.current;
            out.startup_first = rel.startup_first;
            out.tuning = rel.tuning;
            return true;
        }
    }
    return false;
}

template <class VersionMsg>
inline bool supportedVersion(const VersionMsg& v) {
    return supportedVersion(v.Protocol_Version, v.Hw_Version_Major, v.Hw_Version_Minor,
                            v.Hw_Version_Variant, v.Fw_Version_Major, v.Fw_Version_Minor,
                            v.Fw_Version_Revision, v.Fw_Version_Unreleased);
}

template <class VersionMsg>
inline bool resolveEndpoints(const VersionMsg& v, uint32_t commit, Endpoints& out) {
    return resolveEndpoints(v.Protocol_Version, v.Hw_Version_Major, v.Hw_Version_Minor,
                            v.Hw_Version_Variant, v.Fw_Version_Major, v.Fw_Version_Minor,
                            v.Fw_Version_Revision, v.Fw_Version_Unreleased, commit, out);
}

// One outstanding CANSimple SDO transaction on the bus.
// Write ACK = 4 bytes; uint8/bool read = 5 bytes; uint32/float read = 8 bytes.
struct Sdo {
    bool waiting = false;
    bool received = false;
    bool strict_bool = false;
    uint8_t node = 0;
    uint8_t expected_length = 0;
    uint16_t endpoint = 0;
    uint32_t value = 0;

    void cancel() {
        waiting = false;
        received = false;
        strict_bool = false;
        value = 0;
    }

    void begin(uint8_t n, uint16_t ep, uint8_t len, bool is_bool = false) {
        node = n;
        endpoint = ep;
        expected_length = len;
        strict_bool = is_bool;
        value = 0;
        received = false;
        waiting = true;
    }

    void observe(uint32_t id, uint8_t len, const uint8_t* data) {
        if (!waiting || received || !data ||
            id != ((uint32_t(node) << 5) | 5u) ||
            len != expected_length || len < 4 ||
            (uint16_t(data[1]) | (uint16_t(data[2]) << 8)) != endpoint) {
            return;
        }
        if (len == 5) {
            if (strict_bool && data[4] > 1) return;
            value = data[4];
        } else if (len == 8) {
            // Reserved response bytes must be ignored (ODrive CAN protocol).
            value = uint32_t(data[4]) | (uint32_t(data[5]) << 8) |
                    (uint32_t(data[6]) << 16) | (uint32_t(data[7]) << 24);
        }
        received = true;
    }

    template <class IO>
    bool transact(IO& io, uint8_t n, uint16_t ep, bool write,
                  uint8_t expected_len, bool is_bool,
                  uint32_t bits, uint32_t& result) {
        cancel();
        if (io.cancelled() || !io.drain() || io.cancelled()) return false;
        const uint8_t data[8] = {
            uint8_t(write), uint8_t(ep), uint8_t(ep >> 8), 0,
            uint8_t(bits), uint8_t(bits >> 8), uint8_t(bits >> 16), uint8_t(bits >> 24),
        };
        begin(n, ep, expected_len, is_bool);
        if (!io.send((uint32_t(n) << 5) | 4u, write ? 8 : 4, data)) {
            cancel();
            return false;
        }
        const uint32_t started = io.now();
        while (uint32_t(io.now() - started) < 150) {
            if (io.cancelled()) { cancel(); return false; }
            io.pump();
            if (io.cancelled()) { cancel(); return false; }
            if (received) {
                result = value;
                waiting = false;
                strict_bool = false;
                return true;
            }
            io.pause();
        }
        cancel();
        return false;
    }

    template <class IO>
    bool readU32(IO& io, uint8_t n, uint16_t ep, uint32_t& value_out) {
        return transact(io, n, ep, false, 8, false, 0, value_out);
    }

    template <class IO>
    bool readFloat(IO& io, uint8_t n, uint16_t ep, float& value_out) {
        uint32_t bits = 0;
        if (!readU32(io, n, ep, bits)) return false;
        memcpy(&value_out, &bits, 4);
        return isfinite(value_out);
    }

    template <class IO>
    bool readFloatAllowInf(IO& io, uint8_t n, uint16_t ep, float& value_out) {
        uint32_t bits = 0;
        if (!readU32(io, n, ep, bits)) return false;
        memcpy(&value_out, &bits, 4);
        return !isnan(value_out);
    }

    template <class IO>
    bool writeFloat(IO& io, uint8_t n, uint16_t ep, float value_in) {
        if (!isfinite(value_in)) return false;
        uint32_t bits = 0, ignored = 0;
        memcpy(&bits, &value_in, 4);
        return transact(io, n, ep, true, 4, false, bits, ignored);
    }

    template <class IO>
    bool readBool(IO& io, uint8_t n, uint16_t ep, uint8_t& value_out) {
        uint32_t raw = 255;
        if (!transact(io, n, ep, false, 5, true, 0, raw)) return false;
        value_out = uint8_t(raw);
        return true;
    }

    template <class IO>
    bool readU8(IO& io, uint8_t n, uint16_t ep, uint8_t& value_out) {
        uint32_t raw = 255;
        if (!transact(io, n, ep, false, 5, false, 0, raw)) return false;
        value_out = uint8_t(raw);
        return true;
    }
};

}  // namespace odrive_sdo
