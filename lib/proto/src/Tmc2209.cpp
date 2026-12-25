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

core::Status Setup::start(uint8_t address, uint16_t run_current_ma, uint16_t hold_current_ma,
                          uint16_t sense_milliohm)
{
    if (currentSteps(run_current_ma, sense_milliohm) > MAX_CURRENT_STEPS ||
        currentSteps(hold_current_ma, sense_milliohm) > MAX_CURRENT_STEPS) {
        return core::Status::CurrentRange;
    }
    // IHOLDDELAY 6 is the value the datasheet gives for a smooth fall to the hold current. IHOLD
    // has the scale of IRUN.
    const uint32_t irun = irunFor(run_current_ma, sense_milliohm);
    const uint32_t ihold = irunFor(hold_current_ma, sense_milliohm);
    currents_ = (6U << 16U) | (irun << 8U) | ihold;
    address_ = address;
    next(Stage::ReadGconf);
    return core::Status::Ok;
}

void Setup::next(Stage stage)
{
    stage_ = stage;
    part_ = Part::Before;
}

// One transfer of a write: IFCNT, the datagram, IFCNT again and, for a register that can be read,
// the value read back. Ok once all are done.
core::Status Setup::writeStep(hal::IDriverBus& bus, uint8_t reg)
{
    const bool readable = reg == REG_GCONF || reg == REG_CHOPCONF;
    uint32_t seen = 0;
    core::Status status = core::Status::Ok;
    switch (part_) {
    case Part::Before:
        status = readRegister(bus, address_, REG_IFCNT, count_);
        part_ = Part::Write;
        break;
    case Part::Write: {
        const WriteDatagram datagram = makeWrite(address_, reg, value_);
        status = bus.transfer(datagram.data(), datagram.size(), nullptr, 0);
        part_ = Part::After;
        break;
    }
    case Part::After:
        status = readRegister(bus, address_, REG_IFCNT, seen);
        if (status != core::Status::Ok) {
            return status;
        }
        if (((seen - count_) & 0xFFU) != 1U) {
            return core::Status::DriverMismatch;
        }
        if (!readable) {
            return core::Status::Ok;
        }
        part_ = Part::ReadBack;
        break;
    case Part::ReadBack:
        status = readRegister(bus, address_, reg, seen);
        if (status != core::Status::Ok) {
            return status;
        }
        return seen == value_ ? core::Status::Ok : core::Status::DriverMismatch;
    }
    return status == core::Status::Ok ? core::Status::Pending : status;
}

core::Status Setup::step(hal::IDriverBus& bus)
{
    core::Status status = core::Status::Ok;
    uint32_t read = 0;
    switch (stage_) {
    case Stage::ReadGconf:
        status = readRegister(bus, address_, REG_GCONF, read);
        // The reference is internal: with VREF the current would be the milliamps asked for scaled
        // by the potentiometer of the module (#155).
        value_ = (read & ~GCONF_I_SCALE_ANALOG) | GCONF_PDN_DISABLE | GCONF_MSTEP_REG_SELECT;
        next(Stage::WriteGconf);
        break;
    case Stage::WriteGconf:
        status = writeStep(bus, REG_GCONF);
        if (status == core::Status::Ok) {
            next(Stage::ReadChopconf);
        }
        break;
    case Stage::ReadChopconf:
        status = readRegister(bus, address_, REG_CHOPCONF, read);
        value_ = (read & ~CHOPCONF_MRES_MASK) | (MRES_16 << CHOPCONF_MRES_SHIFT);
        next(Stage::WriteChopconf);
        break;
    case Stage::WriteChopconf:
        status = writeStep(bus, REG_CHOPCONF);
        if (status == core::Status::Ok) {
            value_ = currents_;
            next(Stage::WriteCurrents);
        }
        break;
    // IHOLD_IRUN cannot be read; IFCNT is the proof.
    case Stage::WriteCurrents:
        status = writeStep(bus, REG_IHOLD_IRUN);
        if (status == core::Status::Ok) {
            value_ = GSTAT_CLEAR;
            next(Stage::ClearGstat);
        }
        break;
    // Last: from here a set bit means the setup above was lost. Not read back: the bits clear.
    case Stage::ClearGstat:
        return writeStep(bus, REG_GSTAT);
    }
    return status == core::Status::Ok ? core::Status::Pending : status;
}

core::Status configure(hal::IDriverBus& bus, uint8_t address, uint16_t run_current_ma,
                       uint16_t hold_current_ma, uint16_t sense_milliohm)
{
    Setup setup;
    core::Status status = setup.start(address, run_current_ma, hold_current_ma, sense_milliohm);
    if (status != core::Status::Ok) {
        return status;
    }
    do {
        status = setup.step(bus);
    } while (status == core::Status::Pending);
    return status;
}

} // namespace vertex::proto::tmc2209
