#include "vertex/proto/Tmc2209.hpp"

namespace vertex::proto::tmc2209
{

core::Status readRegister(hal::IDriverBus& bus, uint8_t address, uint8_t reg, uint32_t& value)
{
    const ReadRequest request = makeRead(address, reg);
    ReadReply reply{};
    const core::Status status =
        bus.transfer(request.data(), request.size(), reply.data(), reply.size());
    if (status != core::Status::Ok) {
        return status;
    }
    return parseReply(reply, reg, value);
}

core::Status writeRegister(hal::IDriverBus& bus, uint8_t address, uint8_t reg, uint32_t value)
{
    uint32_t before = 0;
    core::Status status = readRegister(bus, address, REG_IFCNT, before);
    if (status != core::Status::Ok) {
        return status;
    }
    const WriteDatagram datagram = makeWrite(address, reg, value);
    status = bus.transfer(datagram.data(), datagram.size(), nullptr, 0);
    if (status != core::Status::Ok) {
        return status;
    }
    uint32_t after = 0;
    status = readRegister(bus, address, REG_IFCNT, after);
    if (status != core::Status::Ok) {
        return status;
    }
    return ((after - before) & 0xFFU) == 1U ? core::Status::Ok : core::Status::DriverMismatch;
}

core::Status readCurrentScale(hal::IDriverBus& bus, uint8_t address, uint8_t& scale,
                              bool& standstill)
{
    uint32_t status_word = 0;
    const core::Status status = readRegister(bus, address, REG_DRV_STATUS, status_word);
    if (status == core::Status::Ok) {
        scale = static_cast<uint8_t>((status_word >> 16U) & 0x1FU);
        standstill = (status_word >> 31U) != 0;
    }
    return status;
}

core::Status checkPowered(hal::IDriverBus& bus, uint8_t address)
{
    uint32_t gstat = 0;
    core::Status status = readRegister(bus, address, REG_GSTAT, gstat);
    for (uint32_t tried = 1; status != core::Status::Ok && tried < GSTAT_TRIES; ++tried) {
        status = readRegister(bus, address, REG_GSTAT, gstat);
    }
    if (status != core::Status::Ok) {
        return status;
    }
    return (gstat & (GSTAT_RESET | GSTAT_DRV_ERR)) == 0 ? core::Status::Ok
                                                        : core::Status::DriverReset;
}

namespace
{

// Writes `value` and reads the register back: for the registers that can be read.
core::Status writeVerified(hal::IDriverBus& bus, uint8_t address, uint8_t reg, uint32_t value)
{
    core::Status status = writeRegister(bus, address, reg, value);
    if (status != core::Status::Ok) {
        return status;
    }
    uint32_t read_back = 0;
    status = readRegister(bus, address, reg, read_back);
    if (status != core::Status::Ok) {
        return status;
    }
    return read_back == value ? core::Status::Ok : core::Status::DriverMismatch;
}

} // namespace

core::Status setSpreadCycle(hal::IDriverBus& bus, uint8_t address, bool spread)
{
    uint32_t gconf = 0;
    const core::Status status = readRegister(bus, address, REG_GCONF, gconf);
    if (status != core::Status::Ok) {
        return status;
    }
    return writeVerified(bus, address, REG_GCONF,
                         spread ? gconf | GCONF_EN_SPREADCYCLE : gconf & ~GCONF_EN_SPREADCYCLE);
}

core::Status configure(hal::IDriverBus& bus, uint8_t address, uint16_t run_current_ma,
                       uint16_t hold_current_ma, uint16_t sense_milliohm)
{
    if (currentSteps(run_current_ma, sense_milliohm) > MAX_CURRENT_STEPS ||
        currentSteps(hold_current_ma, sense_milliohm) > MAX_CURRENT_STEPS) {
        return core::Status::CurrentRange;
    }
    uint32_t gconf = 0;
    core::Status status = readRegister(bus, address, REG_GCONF, gconf);
    if (status != core::Status::Ok) {
        return status;
    }
    // The reference is internal: with VREF the current would be the milliamps asked for scaled by
    // the potentiometer of the module (#155).
    status =
        writeVerified(bus, address, REG_GCONF,
                      (gconf & ~GCONF_I_SCALE_ANALOG) | GCONF_PDN_DISABLE | GCONF_MSTEP_REG_SELECT);
    if (status != core::Status::Ok) {
        return status;
    }
    uint32_t chopconf = 0;
    status = readRegister(bus, address, REG_CHOPCONF, chopconf);
    if (status != core::Status::Ok) {
        return status;
    }
    status = writeVerified(bus, address, REG_CHOPCONF,
                           (chopconf & ~CHOPCONF_MRES_MASK) | (MRES_16 << CHOPCONF_MRES_SHIFT));
    if (status != core::Status::Ok) {
        return status;
    }
    // IHOLD_IRUN cannot be read; IFCNT, checked by writeRegister, is the proof. IHOLDDELAY 6 is the
    // value the datasheet gives for a smooth fall to the hold current.
    // IHOLD has the scale of IRUN.
    const uint32_t irun = irunFor(run_current_ma, sense_milliohm);
    const uint32_t ihold = irunFor(hold_current_ma, sense_milliohm);
    status = writeRegister(bus, address, REG_IHOLD_IRUN, (6U << 16U) | (irun << 8U) | ihold);
    if (status != core::Status::Ok) {
        return status;
    }
    // Last: from here a set bit means the setup above was lost. Not read back: the bits clear.
    return writeRegister(bus, address, REG_GSTAT, GSTAT_CLEAR);
}

} // namespace vertex::proto::tmc2209
