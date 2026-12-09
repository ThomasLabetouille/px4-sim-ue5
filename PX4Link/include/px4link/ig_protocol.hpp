// Host <-> image generator (IG) protocol: the host (SimCore) sends the state, the IG (Unreal) draws it.
// Plain little-endian structs over UDP, shared verbatim by the Unreal plugin (no SimCore dependency).
// A CIGI 4.0 implementation could replace it without touching either side's logic (Docs/adr/0002).
#pragma once

#include <cstdint>

namespace px4link::ig {

constexpr uint32_t kStateMagic = 0x47495350;    // "PSIG"
constexpr uint32_t kCommandMagic = 0x43495350;  // "PSIC"
constexpr uint16_t kVersion = 1;
constexpr uint16_t kDefaultStatePort = 5600;    // host -> IG
constexpr uint16_t kDefaultCommandPort = 5601;  // IG (instructor station) -> host

enum StateFlags : uint32_t {
    kArmed = 1u << 0,
    kPx4Connected = 1u << 1,
    kGnssEnabled = 1u << 2,
    kFrozen = 1u << 3,
    kEkf2Valid = 1u << 4,
};

#pragma pack(push, 8)
struct StatePacket {
    uint32_t magic = kStateMagic;
    uint16_t version = kVersion;
    uint16_t vehicle_type = 0;  // 0 multirotor, 1 fixed wing
    uint64_t time_us = 0;
    double pos_ned[3] = {};     // truth, metres from home
    double vel_ned[3] = {};
    double q_nb[4] = {1, 0, 0, 0};  // w, x, y, z
    double omega_b[3] = {};
    double home_lat_deg = 0, home_lon_deg = 0, home_alt_m = 0;
    double ekf2_pos_ned[3] = {};    // PX4 estimate (LOCAL_POSITION_NED), when kEkf2Valid
    double ekf2_q[4] = {1, 0, 0, 0};
    double airspeed = 0;
    float actuators[8] = {};        // rotor speeds [rad/s] or deflections [rad] + throttle
    uint32_t flags = 0;
    uint32_t reserved = 0;
};

enum class Command : uint32_t {
    Freeze = 1,
    Unfreeze = 2,
    GnssOff = 3,
    GnssOn = 4,
    SetWind = 5,  // args: north, east, down [m/s]
    // Fault injection (scenario files, Tools/px4_flight_test.py --scenario). Same channel as the
    // instructor station: a fault reaches the simulator the same way whoever triggers it.
    GnssJump = 6,       // args: north, east, down offset of the receiver position [m]; zeros to remove
    ActuatorFail = 7,   // args: output index, 1 failed / 0 restored
    PitotBlock = 8,     // args: 1 blocked (reading frozen) / 0 cleared
    MagOffset = 9,      // args: x, y, z disturbance in body axes [G]; zeros to remove
    Turbulence = 10,    // args: sigma x, y, z [m/s]
    BaroOffset = 11,    // args: offset [Pa]
};

struct CommandPacket {
    uint32_t magic = kCommandMagic;
    uint16_t version = kVersion;
    uint16_t reserved = 0;
    uint32_t command = 0;
    uint32_t sequence = 0;
    double args[4] = {};
};
#pragma pack(pop)

static_assert(sizeof(StatePacket) == 248, "IG StatePacket layout changed: bump kVersion");
static_assert(sizeof(CommandPacket) == 48, "IG CommandPacket layout changed: bump kVersion");

}  // namespace px4link::ig
