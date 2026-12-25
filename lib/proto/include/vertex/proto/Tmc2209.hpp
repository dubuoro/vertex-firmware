#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "vertex/core/Status.hpp"
#include "vertex/hal/IDriverBus.hpp"

namespace vertex::proto::tmc2209
{

// The UART datagrams and the setup of a TMC2209, integer only, for both boards (the toolhead's
// extruder driver and the three drivers of the main board). The protocol was exercised on the
// board in the phase 0 spike (experiment 7A).

constexpr uint8_t REG_GCONF = 0x00;
constexpr uint8_t REG_GSTAT = 0x01;
constexpr uint8_t REG_IFCNT = 0x02;
constexpr uint8_t REG_IHOLD_IRUN = 0x10;
constexpr uint8_t REG_CHOPCONF = 0x6C;
constexpr uint8_t REG_DRV_STATUS = 0x6F;

// GSTAT, latched until written back with a one: a power-on, and a shutdown of the driver.
constexpr uint32_t GSTAT_RESET = 1U << 0;
constexpr uint32_t GSTAT_DRV_ERR = 1U << 1;
constexpr uint32_t GSTAT_CLEAR = 7U; // those two and uv_cp
// Reads of GSTAT in a row without a good reply before a driver is taken as lost: line noise is not.
constexpr uint32_t GSTAT_TRIES = 3;
constexpr uint32_t GCONF_EN_SPREADCYCLE = 1U << 2;   // spreadCycle instead of stealthChop
constexpr uint32_t GCONF_I_SCALE_ANALOG = 1U << 0;   // the current is also scaled by VREF
constexpr uint32_t GCONF_PDN_DISABLE = 1U << 6;      // the PDN_UART pin is the UART, not power down
constexpr uint32_t GCONF_MSTEP_REG_SELECT = 1U << 7; // microsteps from CHOPCONF, not from MS1/MS2
constexpr uint32_t CHOPCONF_MRES_SHIFT = 24;
constexpr uint32_t CHOPCONF_MRES_MASK = 0xFU << CHOPCONF_MRES_SHIFT;
constexpr uint32_t MRES_16 = 4; // 1/16 microstep: 0 is 256, each step halves it

constexpr uint8_t SYNC = 0x05;
constexpr uint8_t MASTER_ADDRESS = 0xFF; // the address a reply carries

using WriteDatagram = std::array<uint8_t, 8>;
using ReadRequest = std::array<uint8_t, 4>;
using ReadReply = std::array<uint8_t, 8>;

// CRC-8 of the datagrams: polynomial 0x07, the bits of a byte taken least significant first.
constexpr uint8_t crc8(const uint8_t* data, size_t length)
{
    // unsigned throughout: a uint8_t promotes to int, and mixing it with an unsigned constant trips
    // -Wsign-conversion on some compilers.
    unsigned crc = 0;
    for (size_t i = 0; i < length; ++i) {
        unsigned byte = data[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            const bool feedback = (((crc >> 7U) ^ byte) & 1U) != 0;
            crc = (crc << 1U) & 0xFFU;
            if (feedback) {
                crc ^= 0x07U;
            }
            byte >>= 1U;
        }
    }
    return static_cast<uint8_t>(crc);
}

inline WriteDatagram makeWrite(uint8_t address, uint8_t reg, uint32_t value)
{
    WriteDatagram d = {SYNC,
                       address,
                       static_cast<uint8_t>(reg | 0x80U),
                       static_cast<uint8_t>(value >> 24U),
                       static_cast<uint8_t>(value >> 16U),
                       static_cast<uint8_t>(value >> 8U),
                       static_cast<uint8_t>(value),
                       0};
    d[7] = crc8(d.data(), 7);
    return d;
}

inline ReadRequest makeRead(uint8_t address, uint8_t reg)
{
    ReadRequest r = {SYNC, address, reg, 0};
    r[3] = crc8(r.data(), 3);
    return r;
}

// Checks the sync byte, the master address, the register and the CRC of a reply.
[[nodiscard]] inline core::Status parseReply(const ReadReply& reply, uint8_t reg, uint32_t& value)
{
    if (reply[0] != SYNC || reply[1] != MASTER_ADDRESS || reply[2] != reg ||
        reply[7] != crc8(reply.data(), 7)) {
        return core::Status::DriverReply;
    }
    value = (static_cast<uint32_t>(reply[3]) << 24U) | (static_cast<uint32_t>(reply[4]) << 16U) |
            (static_cast<uint32_t>(reply[5]) << 8U) | static_cast<uint32_t>(reply[6]);
    return core::Status::Ok;
}

[[nodiscard]] core::Status readRegister(hal::IDriverBus& bus, uint8_t address, uint8_t reg,
                                        uint32_t& value);

// CS_ACTUAL, the current scale the driver applies now, 0 to 31, and whether it is at standstill.
// IHOLD_IRUN is write-only: this is how the current setup is seen from outside.
[[nodiscard]] core::Status readCurrentScale(hal::IDriverBus& bus, uint8_t address, uint8_t& scale,
                                            bool& standstill);

// The chopper of one driver: spreadCycle, or stealthChop, the reset value. Read back.
[[nodiscard]] core::Status setSpreadCycle(hal::IDriverBus& bus, uint8_t address, bool spread);

// Writes and proves the driver took it: its IFCNT counts the accepted writes, so a datagram with a
// bad CRC or for another address leaves it where it was.
[[nodiscard]] core::Status writeRegister(hal::IDriverBus& bus, uint8_t address, uint8_t reg,
                                         uint32_t value);

// The steps of 32 that give about `current_ma` RMS with vsense 0:
// I = steps / 32 * 0.325 V / (R_sense + 0.02) / sqrt(2). Whole numbers only.
constexpr uint64_t currentSteps(uint16_t current_ma, uint16_t sense_milliohm)
{
    return (static_cast<uint64_t>(current_ma) * 32U * (sense_milliohm + 20U) * 1414U +
            325U * 1000U * 1000U / 2U) /
           (325U * 1000U * 1000U);
}

constexpr uint64_t MAX_CURRENT_STEPS = 32; // the full scale of IRUN and IHOLD

// The IRUN or IHOLD for that current, 0 to 31: the steps less one, held within the register.
constexpr uint8_t irunFor(uint16_t current_ma, uint16_t sense_milliohm)
{
    const uint64_t steps = currentSteps(current_ma, sense_milliohm);
    const uint64_t clamped =
        steps < 1 ? 1 : (steps > MAX_CURRENT_STEPS ? MAX_CURRENT_STEPS : steps);
    return static_cast<uint8_t>(clamped - 1U);
}

// DriverReset if the driver restarted or shut itself down since configure(), or the status of the
// last read if it does not answer GSTAT_TRIES of them. Either way its setup and the position of its
// axis cannot be trusted.
[[nodiscard]] core::Status checkPowered(hal::IDriverBus& bus, uint8_t address);

// configure() below, one datagram or one read at each step(), for a caller that may not block for
// all of it: some 17 ms at 115200 baud (#269).
class Setup
{
  public:
    // CurrentRange is answered here, with nothing sent.
    [[nodiscard]] core::Status start(uint8_t address, uint16_t run_current_ma,
                                     uint16_t hold_current_ma, uint16_t sense_milliohm);
    // One transfer. Pending while there is more; any other value ends the setup.
    [[nodiscard]] core::Status step(hal::IDriverBus& bus);

  private:
    enum class Stage : uint8_t {
        ReadGconf,
        WriteGconf,
        ReadChopconf,
        WriteChopconf,
        WriteCurrents,
        ClearGstat,
    };
    enum class Part : uint8_t { Before, Write, After, ReadBack }; // of one write

    core::Status writeStep(hal::IDriverBus& bus, uint8_t reg);
    void next(Stage stage);

    uint8_t address_ = 0;
    uint32_t currents_ = 0; // of IHOLD_IRUN
    uint32_t value_ = 0;    // to write in this stage
    uint32_t count_ = 0;    // IFCNT before the write
    Stage stage_ = Stage::ReadGconf;
    Part part_ = Part::Before;
};

// Puts one driver in 1/16 microstep from its registers (the pins MS1 and MS2 are what it starts
// with), sets the run and the hold current, reads back what it can and clears GSTAT. A current
// above the full scale of the sense resistor is Status::CurrentRange, with nothing written. Any
// failure leaves the driver's outputs to the caller's enable line, which stays off.
[[nodiscard]] core::Status configure(hal::IDriverBus& bus, uint8_t address, uint16_t run_current_ma,
                                     uint16_t hold_current_ma, uint16_t sense_milliohm);

} // namespace vertex::proto::tmc2209
