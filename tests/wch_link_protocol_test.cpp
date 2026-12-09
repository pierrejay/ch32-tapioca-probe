// WCH-Link command decoder tests using byte-level minichlink fixtures.
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <map>
#include <type_traits>
#include <vector>

#include "wchlink/protocol.hpp"
#include "wch_link_fixtures.hpp"

namespace F = WchLinkFixtures;
using WchLink::DmiStatus;
using WchLink::DmiOperation;
using WchLink::DmiTransport;

static_assert(std::is_trivially_default_constructible<WchLink::Core>::value,
              "firmware Core must not require C++ global constructors");

namespace
{
bool targetPowerEnabled = true;
unsigned targetPowerCalls = 0;

void switchDutOn(bool enabled)
{
    targetPowerEnabled = enabled;
    ++targetPowerCalls;
}
}

// Configurable fake DMI transport (same role as FakeJtag in protocol_test.cpp).
class FakeDmiPort final : public WchLink::IDmi
{
public:
    bool connect() override { ++connectCalls; return connectResult; }

    DmiStatus readDmi(uint8_t address, uint32_t& value) override
    {
        ++readCalls;
        lastReadAddr = address;
        value = readValue;
        return readStatus;
    }

    DmiStatus writeDmi(uint8_t address, uint32_t value) override
    {
        ++writeCalls;
        lastWriteAddr = address;
        lastWriteValue = value;
        return writeStatus;
    }

    bool getDiagnostics(WchLink::DmiDiagnostics& out) const override
    {
        out = diagnostics;
        return diagnosticsSupported;
    }

    void clearDiagnostics() override
    {
        ++clearDiagnosticsCalls;
        diagnostics = {};
    }

    void disconnect() override { ++disconnectCalls; }

    // configuration
    bool connectResult = true;
    uint32_t readValue = 0x00300500; // CH32V003F4P6 identity register
    DmiStatus readStatus = DmiStatus::Ok;
    DmiStatus writeStatus = DmiStatus::Ok;
    bool diagnosticsSupported = true;
    WchLink::DmiDiagnostics diagnostics;

    // observations
    int connectCalls = 0, readCalls = 0, writeCalls = 0, disconnectCalls = 0;
    int clearDiagnosticsCalls = 0;
    uint8_t lastReadAddr = 0xff, lastWriteAddr = 0xff;
    uint32_t lastWriteValue = 0;
};

// Minimal QingKe debug-module model for CH5xx parts: DMI 0x7f reads 0, the chip
// ID byte lives at 0x40001041 and is only reachable through the program buffer.
class Ch5xxFakeDmiPort final : public WchLink::IDmi
{
public:
    bool connect() override { return true; }

    DmiStatus readDmi(uint8_t address, uint32_t& value) override
    {
        switch (address)
        {
            case 0x7f: value = 0; break;
            case 0x04: value = data0; break;
            case 0x16: value = cmderr << 8; break;
            default: value = 0; break;
        }
        return DmiStatus::Ok;
    }

    DmiStatus writeDmi(uint8_t address, uint32_t value) override
    {
        switch (address)
        {
            case 0x04: data0 = value; break;
            case 0x16: if (value & (7u << 8)) cmderr = 0; break; // W1C
            case 0x20: progbuf0 = value; break;
            case 0x21: progbuf1 = value; break;
            case 0x17: command(value); break;
            default: break;
        }
        return DmiStatus::Ok;
    }

    bool getDiagnostics(WchLink::DmiDiagnostics&) const override { return false; }
    void clearDiagnostics() override {}
    void disconnect() override { ++disconnectCalls; }

    uint32_t x8 = 0x2000abcd; // live firmware's s0
    uint32_t data0 = 0;
    uint32_t cmderr = 0;
    uint32_t progbuf0 = 0, progbuf1 = 0;
    uint8_t chipIdByte = 0x93; // CH585
    bool failExec = false;
    int execCalls = 0, disconnectCalls = 0;

private:
    void command(uint32_t cmd)
    {
        if (cmderr != 0) return; // commands are ignored until cmderr is cleared
        if (cmd == 0x00221008) { data0 = x8; return; }
        if (cmd == 0x00231008) { x8 = data0; return; }
        if (cmd == 0x00271008)
        {
            x8 = data0;
            ++execCalls;
            if (failExec || progbuf0 != 0x00044403 || progbuf1 != 0x00100073)
            {
                cmderr = 3; // exception
                return;
            }
            x8 = (x8 == 0x40001041) ? chipIdByte : 0;
            return;
        }
        cmderr = 2; // unsupported
    }
};

// Full QingKe V4 Debug Module model (e.g. CH32V307) supporting register access,
// single-word memory access, DATA0 autoexec sequential read/write, and RAM
// function execution via jalr x0, 0(x8) + ebreak.
class QingKeFakeDmiPort final : public WchLink::IDmi
{
public:
    struct RamCall
    {
        uint32_t entry;
        uint32_t sp;
        uint32_t a0;
        uint32_t a1;
        uint32_t a2;
        uint32_t checksum;
    };

    bool connect() override { ++connectCalls; return true; }
    void disconnect() override { ++disconnectCalls; }
    bool getDiagnostics(WchLink::DmiDiagnostics&) const override { return false; }
    void clearDiagnostics() override {}

    DmiStatus readDmi(uint8_t address, uint32_t& value) override
    {
        switch (address)
        {
            case 0x7f: value = chipId; break;
            case 0x11: value = dmstatus; break;
            case 0x12: value = 0x00212380u; break; // data0 at 0xe0000380
            case 0x16:
            {
                const bool busy = busyPollsRemaining > 0;
                if (busyPollsRemaining > 0) --busyPollsRemaining;
                value = (busy ? (1u << 12) : 0u) | (cmderr << 8);
                break;
            }
            case 0x04:
                if (busyPollsRemaining > 0)
                {
                    --busyPollsRemaining;
                    return DmiStatus::Busy;
                }
                value = data0;
                if (abstractAuto & 1u) runProgBuf();
                break;
            case 0x05: value = data1; break;
            default: value = 0; break;
        }
        return DmiStatus::Ok;
    }

    DmiStatus writeDmi(uint8_t address, uint32_t value) override
    {
        switch (address)
        {
            case 0x04:
                if (busyPollsRemaining > 0)
                {
                    --busyPollsRemaining;
                    return DmiStatus::Busy;
                }
                data0 = value;
                if (abstractAuto & 1u) runProgBuf();
                break;
            case 0x05: data1 = value; break;
            case 0x10:
                dmcontrolWrites.push_back(value);
                if (value & (1u << 31)) dmstatus = (1u << 9) | (1u << 8);  // halted
                else if (value & (1u << 30)) dmstatus = (1u << 11) | (1u << 10) | (1u << 17); // running
                break;
            case 0x16:
                if (value & (7u << 8)) cmderr = 0;
                break;
            case 0x17:
                if (busyPollsRemaining > 0) { cmderr = 1; break; }
                runCommand(value);
                break;
            case 0x18:
                if (busyPollsRemaining > 0) { cmderr = 1; break; }
                abstractAuto = value;
                break;
            case 0x20: progbuf[0] = value; break;
            case 0x21: progbuf[1] = value; break;
            case 0x22: progbuf[2] = value; break;
            default: break;
        }
        return DmiStatus::Ok;
    }

    uint32_t chipId = 0x30700508u; // CH32V307VCT6
    uint32_t nextRamResultA0 = 0;
    uint32_t checksumAddr = 0x20002010u;
    uint32_t busyDelayPerProgBuf = 0;
    uint32_t busyPollsRemaining = 0;
    uint32_t faultAddress = 0xffffffffu;
    uint32_t dmstatus = (1u << 9) | (1u << 8); // halted by default
    uint32_t regs[32] = {};
    std::map<uint32_t, uint32_t> mem;
    std::vector<RamCall> ramCalls;
    std::vector<uint32_t> dmcontrolWrites;
    int connectCalls = 0;
    int disconnectCalls = 0;

private:
    void runCommand(uint32_t cmd)
    {
        if (cmderr != 0) return;
        const bool postExec = (cmd & (1u << 18)) != 0;
        const bool transfer = (cmd & (1u << 17)) != 0;
        const bool write = (cmd & (1u << 16)) != 0;
        const uint16_t reg = static_cast<uint16_t>(cmd & 0xffffu);

        if (transfer)
        {
            if (reg < 0x1000 || reg >= 0x1020) { cmderr = 2; return; }
            const uint32_t idx = reg - 0x1000;
            if (write) regs[idx] = data0;
            else data0 = regs[idx];
        }
        if (postExec) runProgBuf();
    }

    void runProgBuf()
    {
        busyPollsRemaining = busyDelayPerProgBuf;
        // Single-word read: c.lw x8,0(x8); c.ebreak
        if (progbuf[0] == 0x90024000u)
        {
            regs[8] = mem[regs[8]];
            return;
        }
        // Single-word write: c.sw x8,0(x9); c.ebreak
        if (progbuf[0] == 0x9002c080u)
        {
            mem[regs[9]] = regs[8];
            return;
        }
        // Sequential write: c.lw x8,0(x10); c.lw x9,0(x11); c.sw x8,0(x9); ...
        if (progbuf[0] == 0x41844100u &&
            progbuf[1] == 0x0491c080u &&
            progbuf[2] == 0x9002c184u)
        {
            mem[data1] = data0;
            data1 += 4u;
            return;
        }
        // Sequential read: c.lw x8,0(x11); c.lw x9,0(x8); c.addi x8,4; ...
        if (progbuf[0] == 0x40044180u &&
            progbuf[1] == 0xc1040411u &&
            progbuf[2] == 0x9002c180u)
        {
            if (data1 == faultAddress) { cmderr = 3; return; }
            data0 = mem[data1];
            data1 += 4u;
            return;
        }
        // RAM function execution: jalr x0, 0(x8)
        if (progbuf[0] == 0x00040067u)
        {
            RamCall call{};
            call.entry = regs[8];
            call.sp = regs[2];
            call.a0 = regs[10];
            call.a1 = regs[11];
            call.a2 = regs[12];
            call.checksum = mem[checksumAddr];
            ramCalls.push_back(call);
            regs[10] = nextRamResultA0;
            return;
        }
        cmderr = 3;
    }

    uint32_t data0 = 0;
    uint32_t data1 = 0;
    uint32_t abstractAuto = 0;
    uint32_t cmderr = 0;
    uint32_t progbuf[3] = {};
};

int main()
{
    uint8_t tx[64];

    // ---- CH5xx: DMI 0x7f reads 0, identity comes from R8_CHIP_ID ---------------
    {
        Ch5xxFakeDmiPort port;
        WchLink::Core core;
        core.init();
        const auto r = core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok);
        assert(r.responseLength == 8);
        assert(tx[3] == 0x0b); // CH59x family code, as a genuine WCH-LinkE reports CH585
        assert(tx[4] == 0x93 && tx[5] == 0 && tx[6] == 0 && tx[7] == 0);
        assert(port.execCalls == 1);
        assert(port.x8 == 0x2000abcd); // s0 of the halted firmware preserved
        assert(core.connected());
    }

    // ---- CH582 identity byte maps to the CH58x family --------------------------
    {
        Ch5xxFakeDmiPort port;
        port.chipIdByte = 0x82;
        WchLink::Core core;
        core.init();
        const auto r = core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok);
        assert(tx[3] == 0x07 && tx[4] == 0x82);
        assert(port.x8 == 0x2000abcd);
    }

    // ---- CH5xx progbuf exception: connect fails, x8 still restored -------------
    {
        Ch5xxFakeDmiPort port;
        port.failExec = true;
        WchLink::Core core;
        core.init();
        const auto r = core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::TargetUnavailable);
        assert(memcmp(tx, F::kConnectErrorReply, r.responseLength) == 0);
        assert(port.x8 == 0x2000abcd);
        assert(port.cmderr == 0);
        assert(port.disconnectCalls == 1);
        assert(!core.connected());
    }

    // ---- invalid buffers: no out-of-bounds write -------------------------------
    {
        FakeDmiPort port;
        WchLink::Core core;
        core.init();
        uint8_t guarded[] = {0xa5, 0xa5, 0xa5, 0xa5, 0xa5};

        auto r = core.processPacket(port, F::kIdentifyReq, sizeof(F::kIdentifyReq),
                                    guarded + 1, 3);
        assert(r.responseLength == 0);
        for (uint8_t byte : guarded) assert(byte == 0xa5);

        r = core.processPacket(port, F::kIdentifyReq, sizeof(F::kIdentifyReq),
                               nullptr, 64);
        assert(r.responseLength == 0);

        r = core.processPacket(port, nullptr, 0, tx, sizeof(tx));
        assert(r.responseLength == 4 && tx[0] == 0x82);

        r = core.processPacket(port, F::kIdentifyReq, sizeof(F::kIdentifyReq), tx, 4);
        assert(r.responseLength == 4 && tx[0] == 0x82);
        assert(port.connectCalls == 0 && port.readCalls == 0 && port.writeCalls == 0);
    }

    // ---- identify: exact bytes + session reset ---------------------------------
    {
        FakeDmiPort port;
        WchLink::Core core;
        core.init();
        memset(tx, 0xaa, sizeof(tx));
        const auto r = core.processPacket(port, F::kIdentifyReq, sizeof(F::kIdentifyReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok);
        assert(r.responseLength == sizeof(F::kIdentifyReply));
        assert(memcmp(tx, F::kIdentifyReply, r.responseLength) == 0);
        assert(!core.connected());
    }

    // ---- connect: framed chip identity, session becomes connected --------------
    {
        FakeDmiPort port;
        WchLink::Core core;
        core.init();
        const auto r = core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
        assert(r.responseLength == sizeof(F::kConnectReply));
        assert(port.connectCalls == 1);
        assert(port.readCalls == 1 && port.lastReadAddr == 0x7f);
        assert(core.connected());
        assert(memcmp(tx, F::kConnectReply, r.responseLength) == 0);
    }

    // ---- Power commands do not infer whether an externally powered DUT is alive ----
    {
        FakeDmiPort port;
        WchLink::Core core;
        core.init(switchDutOn);
        targetPowerEnabled = true;
        targetPowerCalls = 0;

        auto r = core.processPacket(port, F::kPowerOffReq, sizeof(F::kPowerOffReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok);
        assert(memcmp(tx, F::kPowerOffReply, sizeof(F::kPowerOffReply)) == 0);
        assert(!targetPowerEnabled && targetPowerCalls == 1);

        r = core.processPacket(port, F::kDmiReadReq, sizeof(F::kDmiReadReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok);
        assert(port.readCalls == 1 && !F::dmiReplyIsError(tx, (uint8_t)r.responseLength));

        r = core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok);
        assert(port.connectCalls == 1 && core.connected());

        r = core.processPacket(port, F::kPowerOnReq, sizeof(F::kPowerOnReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok);
        assert(memcmp(tx, F::kPowerOnReply, sizeof(F::kPowerOnReply)) == 0);
        assert(targetPowerEnabled && targetPowerCalls == 2);

        WchLink::Core unsupported;
        unsupported.init();
        r = unsupported.processPacket(port, F::kPowerOffReq, sizeof(F::kPowerOffReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::UnsupportedCommand);
    }

    // ---- target identity selects the family and is returned big-endian ---------
    {
        struct IdentityCase { uint32_t chipId; uint8_t family; };
        constexpr IdentityCase cases[] = {
            {0x00200600, 0x4e}, // CH32V002F4P6
            {0x00300500, 0x09}, // CH32V003F4P6
            {0x00400600, 0x4e}, // CH32V004F6P1
            {0x00500600, 0x4e}, // CH32V005E6R6
            {0x00600600, 0x4e}, // CH32V006K8U6
            {0x00710600, 0x4e}, // CH32V007E8R6
            {0x035a0601, 0x0d}, // CH32X033F8P6
            {0x035e0601, 0x0d}, // CH32X035F8U6
            {0x10310700, 0x0e}, // CH32L103C8T6
            {0x20370500, 0x05}, // CH32V203F6P6
            {0x20500500, 0xce}, // CH32V205
            {0x2080050c, 0x05}, // CH32V208WBU6
            {0x25004102, 0x01}, // CH32V103C8T6
            {0x30330504, 0x06}, // CH32V303CBT6
            {0x30520508, 0x06}, // CH32V305FBP6
            {0x30700508, 0x06}, // CH32V307VCT6
            {0x3170b508, 0x86}, // CH32V317VCT6
            {0x4150050d, 0xc6}, // CH32H415REU6
            {0x4160050d, 0xc6}, // CH32H416RDU6
            {0x4170051d, 0xc6}, // CH32H417QEU6
            {0x64100500, 0x49}, // CH641F
            {0x64300601, 0x0c}, // CH643W
        };

        for (const IdentityCase& identity : cases)
        {
            FakeDmiPort port;
            port.readValue = identity.chipId;
            WchLink::Core core;
            core.init();
            const auto r = core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
            assert(r.status == WchLink::Status::Ok);
            assert(r.responseLength == 8);
            assert(tx[3] == identity.family);
            assert(tx[4] == (uint8_t)(identity.chipId >> 24));
            assert(tx[5] == (uint8_t)(identity.chipId >> 16));
            assert(tx[6] == (uint8_t)(identity.chipId >> 8));
            assert(tx[7] == (uint8_t)identity.chipId);
            assert(core.connected());
        }
    }

    // ---- connect with no target present: explicit error, session not held ------
    {
        FakeDmiPort port;
        port.connectResult = false;
        WchLink::Core core;
        core.init();
        const auto r = core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::TargetUnavailable);
        assert(r.responseLength == sizeof(F::kConnectErrorReply));
        assert(memcmp(tx, F::kConnectErrorReply, r.responseLength) == 0);
        assert(port.readCalls == 0);
        assert(!core.connected());
    }

    // ---- unreadable or unsupported identity also releases the session ----------
    {
        FakeDmiPort port;
        port.readStatus = DmiStatus::Timeout;
        WchLink::Core core;
        core.init();
        auto r = core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::TargetUnavailable);
        assert(port.disconnectCalls == 1 && !core.connected());

        port = FakeDmiPort{};
        port.readValue = 0xdeadbeef;
        WchLink::Core otherCore;
        otherCore.init();
        r = otherCore.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::TargetUnavailable);
        assert(port.disconnectCalls == 1 && !otherCore.connected());
    }

    // ---- DMI read: big-endian data from the fake, exact fixture reply ----------
    {
        FakeDmiPort port;
        port.readValue = F::dmiReplyData(F::kDmiReadReply); // 0x00030382
        WchLink::Core core;
        core.init();
        const auto r = core.processPacket(port, F::kDmiReadReq, sizeof(F::kDmiReadReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok);
        assert(r.responseLength == 9);
        assert(port.readCalls == 1 && port.lastReadAddr == 0x11);
        assert(port.writeCalls == 0);
        assert(memcmp(tx, F::kDmiReadReply, 9) == 0);
    }

    // ---- DMI write: address + big-endian data reach the wire, data echoed ------
    {
        FakeDmiPort port;
        WchLink::Core core;
        core.init();
        const auto r = core.processPacket(port, F::kDmiWriteReq, sizeof(F::kDmiWriteReq), tx, sizeof(tx));
        assert(r.responseLength == 9);
        assert(port.writeCalls == 1);
        assert(port.lastWriteAddr == 0x10);
        assert(port.lastWriteValue == 0x80000001u);
        assert(port.readCalls == 0);
        assert(memcmp(tx, F::kDmiWriteReply, 9) == 0);
    }

    // ---- DMI error: a transport failure surfaces as host-visible status --------
    {
        FakeDmiPort port;
        port.readStatus = DmiStatus::Timeout;
        WchLink::Core core;
        core.init();
        const auto r = core.processPacket(port, F::kDmiReadReq, sizeof(F::kDmiReadReq), tx, sizeof(tx));
        assert(r.responseLength == 9);
        assert(F::dmiReplyIsError(tx, (uint8_t)r.responseLength));
        assert(tx[8] == 0x02);
    }

    // ---- truncated DMI op: bounded error reply, wire untouched -----------------
    {
        FakeDmiPort port;
        WchLink::Core core;
        core.init();
        const auto r = core.processPacket(port, F::kDmiReadReq, 5, tx, sizeof(tx)); // 4 bytes short
        assert(r.status == WchLink::Status::TruncatedCommand);
        assert(r.responseLength >= 1);
        assert(port.readCalls == 0 && port.writeCalls == 0); // never touched the wire
    }

    // ---- stop: releases the session --------------------------------------------
    {
        FakeDmiPort port;
        WchLink::Core core;
        core.init();
        core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
        assert(core.connected());
        const auto r = core.processPacket(port, F::kStopReq, sizeof(F::kStopReq), tx, sizeof(tx));
        assert(r.responseLength >= 1);
        assert(!core.connected());
        assert(port.disconnectCalls >= 1);
    }

    // ---- private diagnostics: snapshot and clear without touching the wire -----
    {
        FakeDmiPort port;
        port.diagnostics.valid = true;
        port.diagnostics.transport = DmiTransport::Rvswd;
        port.diagnostics.operation = DmiOperation::Read;
        port.diagnostics.address = 0x04;
        port.diagnostics.status = DmiStatus::Parity;
        port.diagnostics.rawStatus = 0x01;
        port.diagnostics.receivedParity = 1;
        port.diagnostics.expectedParity = 0;
        port.diagnostics.rawLength = 5;
        const uint8_t raw[] = {0x12, 0x34, 0x56, 0x78, 0x90};
        memcpy(port.diagnostics.raw, raw, sizeof(raw));
        port.diagnostics.data = 0x12345678;
        port.diagnostics.wireFrames = 0x01020304;
        port.diagnostics.busyReplies = 5;
        port.diagnostics.targetFaults = 6;
        port.diagnostics.parityErrors = 7;
        port.diagnostics.timeouts = 8;

        WchLink::Core core;
        core.init();
        const uint8_t query[] = {0x81, 0x7f, 0x01, 0x00};
        auto r = core.processPacket(port, query, sizeof(query), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && r.responseLength == 43);
        assert(tx[0] == 0x82 && tx[1] == 0x7f && tx[2] == 40);
        assert(tx[3] == 1 && tx[4] == 1 && tx[5] == 1);
        assert(tx[6] == (uint8_t)DmiTransport::Rvswd);
        assert(tx[7] == (uint8_t)DmiOperation::Read && tx[8] == 0x04);
        assert(tx[9] == (uint8_t)DmiStatus::Parity && tx[10] == 1);
        assert(tx[11] == 1 && tx[12] == 0 && tx[13] == 5);
        assert(memcmp(tx + 14, raw, sizeof(raw)) == 0);
        assert(tx[19] == 0x12 && tx[20] == 0x34 && tx[21] == 0x56 && tx[22] == 0x78);
        assert(tx[23] == 0x01 && tx[24] == 0x02 && tx[25] == 0x03 && tx[26] == 0x04);
        assert(tx[39] == 0 && tx[40] == 0 && tx[41] == 0 && tx[42] == 8);
        assert(port.readCalls == 0 && port.writeCalls == 0 && port.connectCalls == 0);

        const uint8_t clear[] = {0x81, 0x7f, 0x01, 0x01};
        r = core.processPacket(port, clear, sizeof(clear), tx, sizeof(tx));
        assert(r.responseLength == 4 && port.clearDiagnosticsCalls == 1);
        assert(!port.diagnostics.valid);
    }

    // ---- unknown command: safe non-empty ack, never a wire transaction ---------
    {
        FakeDmiPort port;
        WchLink::Core core;
        core.init();
        const uint8_t unknown[] = {0x81, 0x99, 0x00};
        const auto r = core.processPacket(port, unknown, sizeof(unknown), tx, sizeof(tx));
        assert(r.status == WchLink::Status::UnsupportedCommand);
        assert(r.responseLength >= 1 && tx[0] == 0x82);
        assert(port.readCalls == 0 && port.writeCalls == 0);
    }

    // ---- wlink CH32V307 fast-flash, verify, ESIG, bulk read & reset -----------
    {
        QingKeFakeDmiPort port;
        port.busyDelayPerProgBuf = 2; // busy survives multiple DMI polls
        port.regs[8] = 0xdead0008u;
        port.regs[9] = 0xdead0009u;
        port.regs[10] = 0xdead000au;
        port.regs[11] = 0xdead000bu;
        port.mem[0x1ffff7e0u] = 0xffff0100u; // 256 KB FLACAP
        port.mem[0x1ffff7e8u] = 0xaeb4abcdu; // UID1
        port.mem[0x1ffff7ecu] = 0x16c6bc45u; // UID2
        port.mem[0x1ffff7f0u] = 0xe339e339u; // UID3
        port.mem[0x4002201cu] = 0x00000200u; // OBR: unprotected, split=2
        port.mem[0x40022020u] = 0xffffffffu; // WPR: unprotected

        WchLink::Core core;
        core.init();

        // 1. SetSpeed returns 0x01 (true for wlink)
        auto r = core.processPacket(port, F::kSetSpeedReq, sizeof(F::kSetSpeedReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && r.responseLength == 4);
        assert(tx[0] == 0x82 && tx[1] == 0x0c && tx[2] == 0x01 && tx[3] == 0x01);

        // 2. Attach CH32V307
        r = core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && r.responseLength == 8);
        assert(tx[3] == 0x06); // CH32V30x family

        // 3. GetChipInfo (81 11 01 06) returns 20 raw ESIG bytes
        const uint8_t getChipInfo[] = {0x81, 0x11, 0x01, 0x06};
        r = core.processPacket(port, getChipInfo, sizeof(getChipInfo), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && r.responseLength == 20);
        assert(tx[0] == 0xff && tx[1] == 0xff && tx[2] == 0x01 && tx[3] == 0x00);
        assert(tx[4] == 0xae && tx[5] == 0xb4 && tx[6] == 0xab && tx[7] == 0xcd);
        assert(tx[16] == 0x30 && tx[17] == 0x70 && tx[18] == 0x05 && tx[19] == 0x08);

        // 4. Read/write protect checks + ROM/RAM split
        const uint8_t chkRdProt[] = {0x81, 0x06, 0x01, 0x01};
        r = core.processPacket(port, chkRdProt, sizeof(chkRdProt), tx, sizeof(tx));
        assert(r.responseLength == 4 && tx[3] == 0x02); // unprotected

        const uint8_t chkWrProt[] = {0x81, 0x06, 0x01, 0x04};
        r = core.processPacket(port, chkWrProt, sizeof(chkWrProt), tx, sizeof(tx));
        assert(r.responseLength == 4 && tx[3] == 0x00); // unprotected

        const uint8_t getSplit[] = {0x81, 0x0d, 0x01, 0x04};
        r = core.processPacket(port, getSplit, sizeof(getSplit), tx, sizeof(tx));
        assert(r.responseLength == 4 && tx[3] == 0x02);

        // Passive inspection commands must preserve live firmware registers x8..x11.
        assert(port.regs[8] == 0xdead0008u && port.regs[9] == 0xdead0009u &&
               port.regs[10] == 0xdead000au && port.regs[11] == 0xdead000bu);

        // Bulk ReadMemory must also preserve x8..x11 while surviving busy polls.
        port.mem[0x08000000u] = 0x11223344u;
        port.mem[0x08000004u] = 0xaabbccddu;
        {
            const uint8_t setRead[] = {0x81, 0x03, 0x08, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08};
            r = core.processPacket(port, setRead, sizeof(setRead), tx, sizeof(tx));
            assert(r.status == WchLink::Status::Ok);
            const uint8_t startRead[] = {0x81, 0x02, 0x01, 0x0c};
            r = core.processPacket(port, startRead, sizeof(startRead), tx, sizeof(tx));
            assert(r.status == WchLink::Status::Ok && tx[3] == 0x0c);
            const size_t readLen = core.nextDataReply(port, tx, sizeof(tx));
            assert(readLen == 8);
            assert(tx[0] == 0x11 && tx[1] == 0x22 && tx[2] == 0x33 && tx[3] == 0x44);
            assert(tx[4] == 0xaa && tx[5] == 0xbb && tx[6] == 0xcc && tx[7] == 0xdd);
            assert(core.nextDataReply(port, tx, sizeof(tx)) == 0);
            assert(port.regs[8] == 0xdead0008u && port.regs[9] == 0xdead0009u &&
                   port.regs[10] == 0xdead000au && port.regs[11] == 0xdead000bu);
        }

        // 5. SetWriteMemoryRegion: 0x08000000, len = 4096 + 300 = 4396 bytes
        const uint32_t totalLen = 4096u + 300u;
        const uint8_t setWrite[] = {
            0x81, 0x01, 0x08,
            0x08, 0x00, 0x00, 0x00,
            0x00, 0x00, (uint8_t)(totalLen >> 8), (uint8_t)totalLen
        };
        r = core.processPacket(port, setWrite, sizeof(setWrite), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && r.responseLength == 4);

        // 6. WriteFlashOP + 446-byte blob (non-4-byte-aligned, like CH32V307!)
        const uint8_t writeFlashOp[] = {0x81, 0x02, 0x01, 0x05};
        r = core.processPacket(port, writeFlashOp, sizeof(writeFlashOp), tx, sizeof(tx));
        assert(r.responseLength == 4 && tx[3] == 0x05);

        uint8_t fakeBlob[446];
        for (size_t i = 0; i < sizeof(fakeBlob); ++i)
            fakeBlob[i] = static_cast<uint8_t>((i * 7u + 3u) & 0xffu);
        for (size_t off = 0; off < sizeof(fakeBlob); off += 64)
        {
            const size_t n = (sizeof(fakeBlob) - off > 64) ? 64 : (sizeof(fakeBlob) - off);
            assert(core.processDataPacket(port, fakeBlob + off, n, tx, sizeof(tx)) == 0);
        }

        // 7. CommitFlashOP (0x07) flushes final 2 bytes + invokes unlock (a0=0x01)
        const uint8_t commitOp[] = {0x81, 0x02, 0x01, 0x07};
        r = core.processPacket(port, commitOp, sizeof(commitOp), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && r.responseLength == 4 && tx[3] == 0x07);
        assert(port.ramCalls.size() == 1);
        assert(port.ramCalls[0].entry == 0x20000000u);
        assert(port.ramCalls[0].sp == 0x20002400u);
        assert(port.ramCalls[0].a0 == 0x01u);
        // Verify trailing 2 bytes of 446-byte blob landed at 0x200001bc padded with 0xFFFF
        const uint32_t expectedTail =
            static_cast<uint32_t>(fakeBlob[444]) |
            (static_cast<uint32_t>(fakeBlob[445]) << 8) |
            0xffff0000u;
        assert(port.mem[0x20000000u + 444u] == expectedTail);

        // 8. WriteFlashAndVerify (0x04) across 2 chunks: 4096 B + 300 B
        const uint8_t startWriteVerify[] = {0x81, 0x02, 0x01, 0x04};
        r = core.processPacket(port, startWriteVerify, sizeof(startWriteVerify), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && tx[3] == 0x04);

        std::vector<uint8_t> image(totalLen);
        for (size_t i = 0; i < image.size(); ++i)
            image[i] = static_cast<uint8_t>((i * 13u + 1u) & 0xffu);

        uint32_t expectedSum0 = 0;
        for (size_t i = 0; i < 4096; i += 4)
            expectedSum0 += (uint32_t)image[i] | ((uint32_t)image[i + 1] << 8) |
                            ((uint32_t)image[i + 2] << 16) | ((uint32_t)image[i + 3] << 24);
        uint32_t expectedSum1 = 0;
        for (size_t i = 4096; i < totalLen; i += 4)
            expectedSum1 += (uint32_t)image[i] | ((uint32_t)image[i + 1] << 8) |
                            ((uint32_t)image[i + 2] << 16) | ((uint32_t)image[i + 3] << 24);

        // Stream chunk 0 (4096 bytes in 64-byte USB packets)
        size_t ep2Len = 0;
        for (size_t off = 0; off < 4096; off += 64)
        {
            ep2Len = core.processDataPacket(port, image.data() + off, 64, tx, sizeof(tx));
            if (off + 64 < 4096) assert(ep2Len == 0);
        }
        assert(ep2Len == 4 && tx[0] == 0x41 && tx[1] == 0x01 && tx[2] == 0x01 && tx[3] == 0x04);
        assert(port.ramCalls.size() == 2);
        assert(port.ramCalls[1].a0 == 0x1du); // unlock | page_erase | program | verify
        assert(port.ramCalls[1].a1 == 0x08000000u);
        assert(port.ramCalls[1].a2 == 4096u);
        assert(port.ramCalls[1].checksum == expectedSum0);

        // Stream chunk 1 (300 bytes -> 64*4 + 44, padded to 512 B page boundary with 0xFF)
        for (size_t off = 4096; off < totalLen; off += 64)
        {
            const size_t n = (totalLen - off > 64) ? 64 : (totalLen - off);
            ep2Len = core.processDataPacket(port, image.data() + off, n, tx, sizeof(tx));
            if (off + n < totalLen) assert(ep2Len == 0);
        }
        assert(ep2Len == 4 && tx[3] == 0x04);
        assert(port.ramCalls.size() == 3);
        assert(port.ramCalls[2].a1 == 0x08001000u);
        assert(port.ramCalls[2].a2 == 300u);
        assert(port.ramCalls[2].checksum == expectedSum1);
        // Trailing bytes 300..511 in DATA_BUF must be padded 0xFFFFFFFF
        assert(port.mem[0x20001000u + 300u] == 0xffffffffu);
        assert(port.mem[0x20001000u + 508u] == 0xffffffffu);

        // 9. Program::End + Soft Reset
        const uint8_t progEnd[] = {0x81, 0x02, 0x01, 0x08};
        r = core.processPacket(port, progEnd, sizeof(progEnd), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && tx[3] == 0x08);

        const uint8_t softReset[] = {0x81, 0x0b, 0x01, 0x01};
        r = core.processPacket(port, softReset, sizeof(softReset), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok);
        assert(!port.dmcontrolWrites.empty());
        assert(port.dmcontrolWrites.back() == 0x00000001u);

        // 10. Bulk ReadMemory (SetReadMemoryRegion + Program::ReadMemory -> EP2 IN BE words)
        port.mem[0x08000000u] = 0x11223344u;
        port.mem[0x08000004u] = 0xaabbccddu;
        const uint8_t setRead[] = {0x81, 0x03, 0x08, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08};
        r = core.processPacket(port, setRead, sizeof(setRead), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok);
        const uint8_t startRead[] = {0x81, 0x02, 0x01, 0x0c};
        r = core.processPacket(port, startRead, sizeof(startRead), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && tx[3] == 0x0c);

        ep2Len = core.nextDataReply(port, tx, sizeof(tx));
        assert(ep2Len == 8);
        assert(tx[0] == 0x11 && tx[1] == 0x22 && tx[2] == 0x33 && tx[3] == 0x44);
        assert(tx[4] == 0xaa && tx[5] == 0xbb && tx[6] == 0xcc && tx[7] == 0xdd);
        assert(core.nextDataReply(port, tx, sizeof(tx)) == 0);
    }

    // ---- wlink flash_op non-zero return surfaces as EP2 error status (0x05) ----
    {
        QingKeFakeDmiPort port;
        WchLink::Core core;
        core.init();
        core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
        const uint8_t setWrite[] = {0x81, 0x01, 0x08, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04};
        core.processPacket(port, setWrite, sizeof(setWrite), tx, sizeof(tx));
        const uint8_t writeOp[] = {0x81, 0x02, 0x01, 0x05};
        core.processPacket(port, writeOp, sizeof(writeOp), tx, sizeof(tx));
        const uint8_t dummyBlob[4] = {0x02, 0x90, 0x02, 0x90};
        core.processDataPacket(port, dummyBlob, sizeof(dummyBlob), tx, sizeof(tx));
        const uint8_t commitOp[] = {0x81, 0x02, 0x01, 0x07};
        auto r = core.processPacket(port, commitOp, sizeof(commitOp), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && tx[3] == 0x07);

        const uint8_t startWrite[] = {0x81, 0x02, 0x01, 0x02};
        core.processPacket(port, startWrite, sizeof(startWrite), tx, sizeof(tx));
        port.nextRamResultA0 = 0x08u; // simulated WRPRTERR
        const uint8_t data[4] = {1, 2, 3, 4};
        const size_t ep2Len = core.processDataPacket(port, data, sizeof(data), tx, sizeof(tx));
        assert(ep2Len == 4 && tx[0] == 0x41 && tx[3] == 0x05);
    }

    // ---- CH32V00x (256 B pages, 1 KiB chunks): trailing partial page padded ----
    {
        QingKeFakeDmiPort port;
        port.chipId = 0x00600600u; // CH32V006 (family 0x4e = CH32V00x)
        port.checksumAddr = 0x20000610u;
        WchLink::Core core;
        core.init();
        auto r = core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && tx[3] == 0x4e);

        // 1024 + 4 = 1028 bytes: chunk 0 fills DATA_BUF with distinctive pattern,
        // chunk 1 writes 4 bytes -> bytes [4..255] MUST be padded with 0xFF.
        const uint8_t setWrite[] = {0x81, 0x01, 0x08, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x04};
        core.processPacket(port, setWrite, sizeof(setWrite), tx, sizeof(tx));
        const uint8_t writeOp[] = {0x81, 0x02, 0x01, 0x05};
        core.processPacket(port, writeOp, sizeof(writeOp), tx, sizeof(tx));
        const uint8_t dummyBlob[4] = {0x02, 0x90, 0x02, 0x90};
        core.processDataPacket(port, dummyBlob, sizeof(dummyBlob), tx, sizeof(tx));
        const uint8_t commitOp[] = {0x81, 0x02, 0x01, 0x07};
        r = core.processPacket(port, commitOp, sizeof(commitOp), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && tx[3] == 0x07);

        const uint8_t startWrite[] = {0x81, 0x02, 0x01, 0x04};
        core.processPacket(port, startWrite, sizeof(startWrite), tx, sizeof(tx));

        uint8_t chunk0[64];
        memset(chunk0, 0x5a, sizeof(chunk0));
        for (size_t i = 0; i < 1024 / 64; ++i)
            core.processDataPacket(port, chunk0, sizeof(chunk0), tx, sizeof(tx));
        assert(port.mem[0x20000200u + 252u] == 0x5a5a5a5au);

        const uint8_t chunk1[4] = {0x11, 0x22, 0x33, 0x44};
        const size_t ep2Len = core.processDataPacket(port, chunk1, sizeof(chunk1), tx, sizeof(tx));
        assert(ep2Len == 4 && tx[3] == 0x04);
        assert(port.mem[0x20000200u] == 0x44332211u);
        for (uint32_t off = 4; off < 256; off += 4)
            assert(port.mem[0x20000200u + off] == 0xffffffffu);
    }

    // ---- CH583: partial-page verify checksum includes 0xFF padding, no FPEC ----
    {
        QingKeFakeDmiPort port;
        port.chipId = 0x83000000u; // CH583 (family 0x07)
        port.checksumAddr = 0x20006010u;
        WchLink::Core core;
        core.init();
        auto r = core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && tx[3] == 0x07);

        // EraseFlash without flash_op must fail on non-FPEC CH583.
        const uint8_t eraseCmd[] = {0x81, 0x02, 0x01, 0x01};
        r = core.processPacket(port, eraseCmd, sizeof(eraseCmd), tx, sizeof(tx));
        assert(r.status == WchLink::Status::TargetUnavailable);

        // Load flash_op, write 4-byte partial page with verify.
        const uint8_t setWrite[] = {0x81, 0x01, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04};
        core.processPacket(port, setWrite, sizeof(setWrite), tx, sizeof(tx));
        const uint8_t writeOp[] = {0x81, 0x02, 0x01, 0x05};
        core.processPacket(port, writeOp, sizeof(writeOp), tx, sizeof(tx));
        const uint8_t dummyBlob[4] = {0x02, 0x90, 0x02, 0x90};
        core.processDataPacket(port, dummyBlob, sizeof(dummyBlob), tx, sizeof(tx));
        const uint8_t commitOp[] = {0x81, 0x02, 0x01, 0x07};
        r = core.processPacket(port, commitOp, sizeof(commitOp), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && tx[3] == 0x07);

        const uint8_t startVerify[] = {0x81, 0x02, 0x01, 0x04};
        core.processPacket(port, startVerify, sizeof(startVerify), tx, sizeof(tx));
        const uint8_t word0[4] = {0x78, 0x56, 0x34, 0x12};
        const size_t ep2Len = core.processDataPacket(port, word0, sizeof(word0), tx, sizeof(tx));
        assert(ep2Len == 4 && tx[3] == 0x04);
        const uint32_t expectedCh583Sum = 0x12345678u + 63u * 0xffffffffu;
        assert(port.ramCalls.back().checksum == expectedCh583Sum);
    }

    // ---- flash_op guards: empty commit, overflow, and reset invalidation -------
    {
        QingKeFakeDmiPort port;
        port.chipId = 0x00300500u; // CH32V003 (code window = 512 bytes)
        WchLink::Core core;
        core.init();
        core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));

        // 1. Empty commit rejected without jumping into RAM.
        const uint8_t writeOp[] = {0x81, 0x02, 0x01, 0x05};
        const uint8_t commitOp[] = {0x81, 0x02, 0x01, 0x07};
        core.processPacket(port, writeOp, sizeof(writeOp), tx, sizeof(tx));
        auto r = core.processPacket(port, commitOp, sizeof(commitOp), tx, sizeof(tx));
        assert(r.status == WchLink::Status::TargetUnavailable);
        assert(port.ramCalls.empty());

        // 2. Oversized flash_op (> 512 B on V003) rejected without jumping.
        core.processPacket(port, writeOp, sizeof(writeOp), tx, sizeof(tx));
        uint8_t bigChunk[64] = {};
        for (int i = 0; i < 9; ++i) // 576 bytes > 512 B
            core.processDataPacket(port, bigChunk, sizeof(bigChunk), tx, sizeof(tx));
        r = core.processPacket(port, commitOp, sizeof(commitOp), tx, sizeof(tx));
        assert(r.status == WchLink::Status::TargetUnavailable);
        assert(port.ramCalls.empty());

        // 3. Valid commit then Soft Reset invalidates flashOpLoaded_.
        core.processPacket(port, writeOp, sizeof(writeOp), tx, sizeof(tx));
        const uint8_t validBlob[4] = {0x02, 0x90, 0x02, 0x90};
        core.processDataPacket(port, validBlob, sizeof(validBlob), tx, sizeof(tx));
        r = core.processPacket(port, commitOp, sizeof(commitOp), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok && tx[3] == 0x07);

        const uint8_t softReset[] = {0x81, 0x0b, 0x01, 0x01};
        r = core.processPacket(port, softReset, sizeof(softReset), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok);

        const uint8_t setWrite[] = {0x81, 0x01, 0x08, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04};
        core.processPacket(port, setWrite, sizeof(setWrite), tx, sizeof(tx));
        const uint8_t startWrite[] = {0x81, 0x02, 0x01, 0x02};
        r = core.processPacket(port, startWrite, sizeof(startWrite), tx, sizeof(tx));
        assert(r.status == WchLink::Status::TargetUnavailable);

        // 4. FPEC EraseFlash detects WRPRTERR and re-locks FLASH_CTLR.
        port.mem[0x4002200cu] = 1u << 4; // STATR.WRPRTERR set, BSY=0
        const uint8_t eraseCmd[] = {0x81, 0x02, 0x01, 0x01};
        r = core.processPacket(port, eraseCmd, sizeof(eraseCmd), tx, sizeof(tx));
        assert(r.status == WchLink::Status::TargetUnavailable);
        assert((port.mem[0x40022010u] & (1u << 7)) != 0); // LOCK restored
    }

    // ---- ReadMemory per-64B-packet cmderr detection restores x8..x11 ----------
    {
        QingKeFakeDmiPort port;
        port.regs[8] = 0x11110008u;
        port.regs[9] = 0x11110009u;
        port.regs[10] = 0x1111000au;
        port.regs[11] = 0x1111000bu;
        // 128 bytes: word 10 faults with cmderr=3 inside the first 64-byte slice.
        port.faultAddress = 0x08000000u + 40u;
        WchLink::Core core;
        core.init();
        core.processPacket(port, F::kConnectReq, sizeof(F::kConnectReq), tx, sizeof(tx));

        const uint8_t setRead[] = {0x81, 0x03, 0x08, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80};
        auto r = core.processPacket(port, setRead, sizeof(setRead), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok);
        const uint8_t startRead[] = {0x81, 0x02, 0x01, 0x0c};
        r = core.processPacket(port, startRead, sizeof(startRead), tx, sizeof(tx));
        assert(r.status == WchLink::Status::Ok);

        // Per-64B waitAbstract must detect cmderr before shipping the slice,
        // stop bulk read, and restore live target registers x8..x11.
        assert(core.nextDataReply(port, tx, sizeof(tx)) == 0);
        assert(!core.bulkReadActive());
        assert(port.regs[8] == 0x11110008u && port.regs[9] == 0x11110009u &&
               port.regs[10] == 0x1111000au && port.regs[11] == 0x1111000bu);
    }

    // ---- TRANSPORT INVARIANT: every fixture command yields a non-empty reply ---
    // This is the "never stall EP1" guarantee across the whole command set.
    {
        for (size_t i = 0; i < F::kCount; ++i)
        {
            FakeDmiPort port;
            WchLink::Core core;
            core.init();
            const F::Fixture& f = F::kAll[i];
            const auto r = core.processPacket(port, f.request, f.requestLen, tx, sizeof(tx));
            assert(r.responseLength >= 1);
            assert(tx[0] == 0x82);
        }
    }

    printf("wch_link_protocol_test: all cases OK\n");
    return 0;
}
