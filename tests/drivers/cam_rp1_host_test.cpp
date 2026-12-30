/* Host ASan/UBSan unit test suite for RP1 CSI-2 Camera driver (cam_rp1_regs.hpp).
 *
 * Verifies:
 *   (a) Synopsys DesignWare I2C register framing, RESTART/STOP, NACK/TX_ABRT & recovery
 *   (b) Multi-sensor auto-probe dispatch (IMX219, OV5647, IMX708+DW9807, IMX477, IMX296)
 *       and IMX219 mode register sequences + exposure/gain math
 *   (c) RP1 Synopsys D-PHY hsfreqrange lookup across all 5 sensors, test-bus 0x44
 *       transaction, LP-11 sequencing, and CSI-2 64-bit RP1 DMA address latching
 *   (d) Conversion of packed RGGB10 to 2vuy video
 *   (e) Automatic exposure and white balance
 *   (f) Properties, formats and buffer queues for macOS's camera service
 */

#include "../../drivers/camera/cam_rp1_regs.hpp"
#include "../../drivers/camera/cam_picture.hpp"
#include "../../drivers/camera/cam_video_protocol.hpp"

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <cstring>
#include <map>
#include <utility>
#include <vector>

namespace {

using namespace pectin::cam;

void noop_delay_us(uint32_t) noexcept {}

/* =========================================================================
 * Mock Synopsys DesignWare I2C Controller with attached virtual I2C slaves
 * ========================================================================= */
struct MockI2cSlave {
    bool reg8_mode = false;
    std::map<uint16_t, uint8_t> regs;
};

struct MockDwI2cBus {
    uint32_t con = 0u;
    uint32_t tar = 0u;
    uint32_t enable = 0u;
    uint32_t ss_hcnt = 0u, ss_lcnt = 0u;
    uint32_t fs_hcnt = 0u, fs_lcnt = 0u;
    uint32_t sda_hold = 0u, spklen = 0u;
    uint32_t raw_intr = 0u;
    uint32_t tx_abrt_src = 0u;

    std::map<uint8_t, MockI2cSlave> slaves;
    std::vector<uint8_t> cur_tx;
    std::vector<uint8_t> rx_fifo;
    size_t rx_head = 0u;
    uint16_t read_cursor = 0u;
    bool have_addr = false;
    uint32_t restart_seen = 0u;
    uint32_t stop_seen = 0u;

    void flush_write() {
        auto it = slaves.find(static_cast<uint8_t>(tar & 0x7Fu));
        if (it == slaves.end()) {
            raw_intr |= kDwIntrTxAbrt;
            tx_abrt_src |= 1u; /* ABRT_7B_ADDR_NOACK */
            cur_tx.clear();
            return;
        }
        MockI2cSlave &sl = it->second;
        const size_t addr_len = sl.reg8_mode ? 1u : 2u;
        if (cur_tx.size() >= addr_len) {
            const uint16_t reg = sl.reg8_mode
                                     ? static_cast<uint16_t>(cur_tx[0])
                                     : static_cast<uint16_t>((static_cast<uint16_t>(cur_tx[0]) << 8) | cur_tx[1]);
            read_cursor = reg;
            have_addr = true;
            for (size_t i = addr_len; i < cur_tx.size(); ++i) {
                sl.regs[static_cast<uint16_t>(reg + (i - addr_len))] = cur_tx[i];
            }
        }
        cur_tx.clear();
    }

    uint32_t rd32(uint32_t off) noexcept {
        switch (off) {
            case kDwIcCon:          return con;
            case kDwIcTar:          return tar;
            case kDwIcEnable:       return enable;
            case kDwIcEnableStatus: return enable & 1u;
            case kDwIcRawIntrStat:  return raw_intr;
            case kDwIcTxAbrtSource: return tx_abrt_src;
            case kDwIcClrIntr:
                raw_intr = 0u;
                tx_abrt_src = 0u;
                return 0u;
            case kDwIcClrTxAbrt:
                raw_intr &= ~kDwIntrTxAbrt;
                tx_abrt_src = 0u;
                return 0u;
            case kDwIcStatus: {
                uint32_t st = kDwStatusTfnf | kDwStatusTfe;
                if (rx_head < rx_fifo.size()) st |= kDwStatusRfne;
                return st;
            }
            case kDwIcDataCmd: {
                assert(rx_head < rx_fifo.size());
                const uint8_t b = rx_fifo[rx_head++];
                if (rx_head == rx_fifo.size()) {
                    rx_fifo.clear();
                    rx_head = 0u;
                }
                return b;
            }
            default: return 0u;
        }
    }

    void wr32(uint32_t off, uint32_t val) noexcept {
        switch (off) {
            case kDwIcCon:       con = val; break;
            case kDwIcTar:       tar = val; break;
            case kDwIcEnable:    enable = val & 1u; break;
            case kDwIcSsSclHcnt: ss_hcnt = val; break;
            case kDwIcSsSclLcnt: ss_lcnt = val; break;
            case kDwIcFsSclHcnt: fs_hcnt = val; break;
            case kDwIcFsSclLcnt: fs_lcnt = val; break;
            case kDwIcSdaHold:   sda_hold = val; break;
            case kDwIcFsSpklen:  spklen = val; break;
            case kDwIcDataCmd: {
                if (val & kDwCmdRestart) ++restart_seen;
                if (val & kDwCmdRead) {
                    if (!cur_tx.empty()) flush_write();
                    auto it = slaves.find(static_cast<uint8_t>(tar & 0x7Fu));
                    if (it == slaves.end()) {
                        raw_intr |= kDwIntrTxAbrt;
                        tx_abrt_src |= 1u;
                    } else {
                        const uint8_t b = it->second.regs.count(read_cursor)
                                              ? it->second.regs[read_cursor]
                                              : 0u;
                        ++read_cursor;
                        rx_fifo.push_back(b);
                    }
                } else {
                    cur_tx.push_back(static_cast<uint8_t>(val & 0xFFu));
                }
                if (val & kDwCmdStop) {
                    ++stop_seen;
                    if (!cur_tx.empty()) flush_write();
                    have_addr = false;
                }
                break;
            }
            default: break;
        }
    }
};

/* =========================================================================
 * Mock D-PHY & CSI-2 Register File
 * ========================================================================= */
struct MockDphyBus {
    std::vector<std::pair<uint32_t, uint32_t>> log;
    uint32_t tst_ctrl0 = 0u;
    uint32_t tst_ctrl1 = 0u;
    uint8_t latched_addr = 0u;
    std::map<uint8_t, uint8_t> test_regs;

    uint32_t rd32(uint32_t off) const noexcept {
        if (off == kDphyPhyTstCtrl0) return tst_ctrl0;
        if (off == kDphyPhyTstCtrl1) {
            auto it = test_regs.find(latched_addr);
            const uint8_t rd = (it != test_regs.end()) ? it->second : 0u;
            return (tst_ctrl1 & ~0xFF00u) | (static_cast<uint32_t>(rd) << 8);
        }
        return 0u;
    }

    void wr32(uint32_t off, uint32_t val) noexcept {
        log.push_back({off, val});
        if (off == kDphyPhyTstCtrl1) {
            tst_ctrl1 = val;
        } else if (off == kDphyPhyTstCtrl0) {
            const bool prev_clk = (tst_ctrl0 & kDphyTstCtrl0Clk) != 0u;
            const bool new_clk  = (val & kDphyTstCtrl0Clk) != 0u;
            const bool testen   = (tst_ctrl1 & kDphyTstCtrl1TestEn) != 0u;
            /* Falling edge with TESTEN=1 latches address; rising edge with TESTEN=0 writes data */
            if (prev_clk && !new_clk && testen) {
                latched_addr = static_cast<uint8_t>(tst_ctrl1 & 0xFFu);
            } else if (!prev_clk && new_clk && !testen) {
                test_regs[latched_addr] = static_cast<uint8_t>(tst_ctrl1 & 0xFFu);
            }
            tst_ctrl0 = val;
        }
    }
};

struct MockCsi2Bus {
    std::vector<std::pair<uint32_t, uint32_t>> writes;
    uint32_t rd32(uint32_t) const noexcept { return 0u; }
    void wr32(uint32_t off, uint32_t val) noexcept { writes.push_back({off, val}); }
};

/* =========================================================================
 * Test (a): DW-I2C register framing, NACK/TX_ABRT, recovery, timing
 * ========================================================================= */
void test_dw_i2c_framing() {
    /* 1. Timing calculation sanity for 200 MHz clk_sys */
    const auto ss = compute_dw_i2c_timing(kRp1ClkSysHz, false);
    const auto fs = compute_dw_i2c_timing(kRp1ClkSysHz, true);
    assert(ss.hcnt > 800u && ss.hcnt < 900u);
    assert(ss.lcnt > 1100u && ss.lcnt < 1200u);
    assert(fs.hcnt > 150u && fs.hcnt < 210u);
    assert(fs.lcnt > 300u && fs.lcnt < 350u);
    assert(fs.spklen == 10u);

    MockDwI2cBus bus{};
    bus.slaves[0x10u] = MockI2cSlave{false, {}};
    bus.slaves[0x0Cu] = MockI2cSlave{true, {{0x02u, 0xA5u}}};

    DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us, kRp1ClkSysHz);
    assert(i2c.init(false));
    assert(bus.ss_hcnt == ss.hcnt && bus.ss_lcnt == ss.lcnt);

    /* 2. 16-bit reg address -> 8-bit & 16-bit BE write/read */
    assert(i2c.write_reg16_u8(0x10u, 0x0100u, 0x01u) == I2cStatus::Ok);
    uint8_t v8 = 0u;
    assert(i2c.read_reg16_u8(0x10u, 0x0100u, v8) == I2cStatus::Ok);
    assert(v8 == 0x01u);
    assert(bus.restart_seen >= 1u);
    assert(bus.stop_seen >= 2u);

    assert(i2c.write_reg16_u16be(0x10u, 0x0160u, 0x06E3u) == I2cStatus::Ok);
    assert(bus.slaves[0x10u].regs[0x0160u] == 0x06u);
    assert(bus.slaves[0x10u].regs[0x0161u] == 0xE3u);
    uint16_t v16 = 0u;
    assert(i2c.read_reg16_u16be(0x10u, 0x0160u, v16) == I2cStatus::Ok);
    assert(v16 == 0x06E3u);

    /* 3. 16-bit LE read (IMX296) */
    bus.slaves[0x10u].regs[0x3148u] = 0x00u;
    bus.slaves[0x10u].regs[0x3149u] = 0x4Au;
    uint16_t le16 = 0u;
    assert(i2c.read_reg16_u16le(0x10u, 0x3148u, le16) == I2cStatus::Ok);
    assert(le16 == 0x4A00u);

    /* 4. 8-bit reg address (DW9807 VCM) */
    uint8_t vcm = 0u;
    assert(i2c.read_reg8_u8(0x0Cu, 0x02u, vcm) == I2cStatus::Ok);
    assert(vcm == 0xA5u);
    assert(i2c.write_reg8_u8(0x0Cu, 0x03u, 0x3Fu) == I2cStatus::Ok);
    assert(bus.slaves[0x0Cu].regs[0x03u] == 0x3Fu);

    /* 5. NACK / TX_ABRT on missing device + clean recovery for subsequent valid xfer */
    uint16_t missing = 0u;
    assert(i2c.read_reg16_u16be(0x36u, 0x300Au, missing) == I2cStatus::TxAbort);
    assert((i2c.last_abort_source() & 1u) != 0u);
    assert(i2c.read_reg16_u16be(0x10u, 0x0160u, v16) == I2cStatus::Ok);
    assert(v16 == 0x06E3u);

    /* 6. Invalid argument guards */
    assert(i2c.xfer(0x80u, &v8, 1u, nullptr, 0u) == I2cStatus::InvalidArg);
    assert(i2c.xfer(0x10u, nullptr, 0u, nullptr, 0u) == I2cStatus::InvalidArg);
    printf("[PASS] test_dw_i2c_framing\n");
}

/* =========================================================================
 * Test (b): Multi-sensor auto-probe dispatch & IMX219 exposure/gain/mode math
 * ========================================================================= */
void test_sensor_probe_and_imx219() {
    /* An interrupted unlock or PLL change must never continue programming. */
    struct Sensor {
        unsigned writes = 0, fail = 0;
        I2cStatus write_reg16_u8(uint8_t addr, uint16_t, uint8_t) {
            assert(addr == kImx219I2cAddr);
            return ++writes == fail ? I2cStatus::TxAbort : I2cStatus::Ok;
        }
    };
    Sensor success;
    assert(imx219_standby(success) == I2cStatus::Ok);
    for (unsigned i = 1; i <= success.writes; ++i) {
        Sensor interrupted{0, i};
        assert(imx219_standby(interrupted) == I2cStatus::TxAbort);
        assert(interrupted.writes == i);
    }

    /* 1. Empty bus -> probe returns false cleanly */
    {
        MockDwI2cBus bus{};
        DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us);
        assert(i2c.init(false));
        SensorProbeResult res{};
        assert(!probe_known_sensors(i2c, res));
        assert(res.id == SensorId::None);
    }

    /* 2. IMX219 probe + full mode init (1640x1232 & 1280x720) */
    {
        MockDwI2cBus bus{};
        bus.slaves[0x10u] = MockI2cSlave{false, {{0x0000u, 0x02u}, {0x0001u, 0x19u}}};
        DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us);
        assert(i2c.init(false));
        SensorProbeResult res{};
        assert(probe_known_sensors(i2c, res));
        assert(res.id == SensorId::Imx219);
        assert(res.raw_id_reg == 0x0219u);
        assert(res.entry->full_mode_init_ready);

        /* Configure mode 0: 1640x1232@30 */
        assert(imx219_configure_mode(i2c, kImx219Modes[0], false) == I2cStatus::Ok);
        auto &r = bus.slaves[0x10u].regs;
        assert(r[kImx219RegModeSelect] == 0x00u); /* stays in standby */
        assert(r[kImx219RegCsiLaneMode] == 0x01u); /* 2-lane */
        assert(r[0x018Cu] == 0x0Au && r[0x018Du] == 0x0Au); /* RAW10 */
        assert(r[kImx219RegOppxckDiv] == 10u);
        auto word = [&](uint16_t reg) { return r[reg] * 256u + r[reg + 1]; };
        assert(word(kImx219RegExckFreq) == 24u * 256);
        assert(word(kImx219RegPllVtMpy) == 57);
        assert(word(kImx219RegPllOpMpy) == 114);
        assert(word(kImx219RegDigitalGain) == 256);
        assert(r[0x30eb] == 9 && r[0x479b] == 14);
        assert(((static_cast<uint16_t>(r[0x016Cu]) << 8) | r[0x016Du]) == 1640u);
        assert(((static_cast<uint16_t>(r[0x016Eu]) << 8) | r[0x016Fu]) == 1232u);
        assert(((static_cast<uint16_t>(r[0x0160u]) << 8) | r[0x0161u]) == 1763u);
        assert(((static_cast<uint16_t>(r[0x0162u]) << 8) | r[0x0163u]) == 3448u);
        assert(r[kImx219RegBinningH] == 1u && r[kImx219RegBinningV] == 1u);

        /* Configure mode 1: 1280x720@30 with test pattern bars */
        assert(imx219_configure_mode(i2c, kImx219Modes[1], true) == I2cStatus::Ok);
        assert(((static_cast<uint16_t>(r[0x016Cu]) << 8) | r[0x016Du]) == 1280u);
        assert(((static_cast<uint16_t>(r[0x016Eu]) << 8) | r[0x016Fu]) == 720u);
        assert(((static_cast<uint16_t>(r[0x0164u]) << 8) | r[0x0165u]) == 360u);
        assert(((static_cast<uint16_t>(r[0x0166u]) << 8) | r[0x0167u]) == 360u + 2560u - 1u);
        assert(((static_cast<uint16_t>(r[0x0600u]) << 8) | r[0x0601u]) == 2u);
    }

    /* 3. OV5647 (v1) */
    {
        MockDwI2cBus bus{};
        bus.slaves[0x36u] = MockI2cSlave{false, {{0x300Au, 0x56u}, {0x300Bu, 0x47u}}};
        DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us);
        assert(i2c.init(false));
        SensorProbeResult res{};
        assert(probe_known_sensors(i2c, res));
        assert(res.id == SensorId::Ov5647 && res.raw_id_reg == 0x5647u);
        assert(res.entry->full_mode_init_ready);

        /* 1280x720@30, still in standby with idle lanes */
        assert(ov5647_configure_mode(i2c) == I2cStatus::Ok);
        auto &r = bus.slaves[0x36u].regs;
        auto word = [&](uint16_t reg) { return r[reg] * 256u + r[reg + 1]; };
        assert(r.count(kOv5647RegStandby) == 0u);
        assert(r[kOv5647RegMipiCtrl] == 0x25u && r[kOv5647RegFrameOff] == 0x0fu);
        assert(word(kOv5647RegXOutputSize) == 1280u && word(kOv5647RegYOutputSize) == 720u);
        assert(word(kOv5647RegLineLength) == 1796u && word(kOv5647RegFrameLength) == 1639u);
        /* The binned window holds the picture and its offset, and an odd offset makes GBRG RGGB. */
        const uint32_t rows = (word(kOv5647RegYEnd) - word(kOv5647RegYStart) + 1u) / 2u;
        assert(word(kOv5647RegYOffset) % 2u == 1u && word(kOv5647RegYOffset) + 720u <= rows);
        assert(word(0x3804u) - word(0x3800u) + 1u >= (1280u + r[0x3811u]) * 2u);
        assert(r[kOv5647RegManual] == 3u && r[kOv5647RegAwb] == 0u && r[kOv5647RegTestPattern] == 0u);
        assert(word(kOv5647RegExposure + 1u) == (1639u / 2u) << 4 && word(kOv5647RegGain) == 16u);

        /* Exposure in 1/16 lines with four lines of margin, gain in 1/16 */
        assert(ov5647_set_exposure(i2c, 5000u, 1639u) == I2cStatus::Ok);
        assert(r[kOv5647RegExposure] == 0u && word(kOv5647RegExposure + 1u) == 1635u << 4);
        assert(ov5647_set_exposure(i2c, 0x1234u, 0x7fffu) == I2cStatus::Ok);
        assert(r[kOv5647RegExposure] == 1u && word(kOv5647RegExposure + 1u) == 0x2340u);
        assert(ov5647_gain_x256_to_reg(128u) == 16u && ov5647_gain_x256_to_reg(256u) == 16u);
        assert(ov5647_gain_x256_to_reg(2048u) == 128u && ov5647_gain_x256_to_reg(99999u) == 1023u);

        assert(ov5647_set_stream(i2c, true) == I2cStatus::Ok);
        assert(r[kOv5647RegStandby] == 1u && r[kOv5647RegMipiCtrl] == 0x24u && r[kOv5647RegFrameOff] == 0u);
        assert(ov5647_set_stream(i2c, false) == I2cStatus::Ok);
        assert(r[kOv5647RegStandby] == 0u && r[kOv5647RegMipiCtrl] == 0x25u && r[kOv5647RegFrameOff] == 0x0fu);
    }

    /* 4. IMX708 (v3) + DW9807 VCM */
    {
        MockDwI2cBus bus{};
        bus.slaves[0x1Au] = MockI2cSlave{false, {{0x0016u, 0x07u}, {0x0017u, 0x08u}}};
        bus.slaves[0x0Cu] = MockI2cSlave{true,  {{0x02u, 0x00u}}};
        DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us);
        assert(i2c.init(false));
        SensorProbeResult res{};
        assert(probe_known_sensors(i2c, res));
        assert(res.id == SensorId::Imx708 && res.raw_id_reg == 0x0708u && res.vcm_present);
    }

    /* 5. IMX477 (HQ) */
    {
        MockDwI2cBus bus{};
        bus.slaves[0x1Au] = MockI2cSlave{false, {{0x0016u, 0x04u}, {0x0017u, 0x77u}}};
        DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us);
        assert(i2c.init(false));
        SensorProbeResult res{};
        assert(probe_known_sensors(i2c, res));
        assert(res.id == SensorId::Imx477 && res.raw_id_reg == 0x0477u && !res.vcm_present);
    }

    /* 6. IMX296 (GS) color (0x4a00) and monochrome (0xca00) */
    for (int mono = 0; mono <= 1; ++mono) {
        MockDwI2cBus bus{};
        const uint8_t hi = mono ? 0xCAu : 0x4Au;
        bus.slaves[0x1Au] = MockI2cSlave{false, {{0x3148u, 0x00u}, {0x3149u, hi}}};
        DwI2cMaster<MockDwI2cBus, void (*)(uint32_t) noexcept> i2c(bus, noop_delay_us);
        assert(i2c.init(false));
        SensorProbeResult res{};
        assert(probe_known_sensors(i2c, res));
        assert(res.id == SensorId::Imx296 && res.mono == (mono == 1));
    }

    /* 7. IMX219 exposure clamping & analog gain math */
    assert(imx219_clamp_exposure(0u, 1763u) == 4u);
    assert(imx219_clamp_exposure(500u, 1763u) == 500u);
    assert(imx219_clamp_exposure(5000u, 1763u) == 1759u);

    assert(imx219_gain_x256_to_reg(128u) == 0u);   /* <1x clamps to 0 */
    assert(imx219_gain_x256_to_reg(256u) == 0u);   /* 1.0x -> 0 */
    assert(imx219_gain_x256_to_reg(512u) == 128u); /* 2.0x -> 128 */
    assert(imx219_gain_x256_to_reg(1024u) == 192u);/* 4.0x -> 192 */
    assert(imx219_gain_x256_to_reg(2048u) == 224u);/* 8.0x -> 224 */
    assert(imx219_gain_x256_to_reg(9999u) == 232u);/* max clamp -> 232 (10.67x) */
    assert(imx219_reg_to_gain_x256(0u) == 256u);
    assert(imx219_reg_to_gain_x256(128u) == 512u);
    assert(imx219_reg_to_gain_x256(192u) == 1024u);
    assert(imx219_reg_to_gain_x256(224u) == 2048u);
    printf("[PASS] test_sensor_probe_and_imx219\n");
}

/* =========================================================================
 * Test (c): D-PHY hsfreqrange lookup, LP-11 sequencing, and CSI-2 DMA latch
 * ========================================================================= */
void test_dphy_and_csi2() {
    uint8_t code = 0u;
    /* Out-of-range checks */
    assert(!dphy_lookup_hsfreqrange(79u, code));
    assert(!dphy_lookup_hsfreqrange(1501u, code));

    /* All 5 official Pi cameras' link frequencies (DDR = 2 * link_freq_mhz) */
    assert(dphy_lookup_hsfreqrange(221u * 2u, code) && code == 0x05u); /* OV5647: 442 Mbps */
    assert(dphy_lookup_hsfreqrange(450u * 2u, code) && code == 0x29u); /* IMX708/477: 900 Mbps */
    assert(dphy_lookup_hsfreqrange(456u * 2u, code) && code == 0x29u); /* IMX219: 912 Mbps */
    assert(dphy_lookup_hsfreqrange(594u * 2u, code) && code == 0x3bu); /* IMX296: 1188 Mbps */

    /* Boundary checks across full 80..1500 Mbps range */
    assert(dphy_lookup_hsfreqrange(80u, code) && code == 0x00u);
    assert(dphy_lookup_hsfreqrange(1500u, code) && code == 0x2cu);
    for (uint32_t mbps = 80u; mbps <= 1500u; ++mbps) {
        assert(dphy_lookup_hsfreqrange(mbps, code));
    }

    /* Verify D-PHY start sequence & test-bus write of (0x29 << 1) = 0x52 to reg 0x44 */
    MockDphyBus dphy{};
    assert(!dphy_start_rx(dphy, noop_delay_us, 2u, 0x800001c8u, code));
    assert(dphy.log.empty());
    assert(dphy_start_rx(dphy, noop_delay_us, 2u, 456u, code));
    assert(code == 0x29u);
    assert(dphy.test_regs[kDphyTestRegHsRxLane0] == static_cast<uint8_t>(0x29u << 1));
    /* Final writes must release PHY_SHUTDOWNZ=1, DPHY_RSTZ=1, RESETN=0xffffffff */
    assert(dphy.log.size() >= 10u);
    assert(dphy.log[dphy.log.size() - 3] == std::make_pair(kDphyPhyShutdownZ, 1u));
    assert(dphy.log[dphy.log.size() - 2] == std::make_pair(kDphyDphyRstZ, 1u));
    assert(dphy.log[dphy.log.size() - 1] == std::make_pair(kDphyResetN, 0xFFFFFFFFu));

    /* Verify CSI-2 16-byte shifted 64-bit RP1 DMA programming & ADDR1-before-ADDR0 latch order */
    MockCsi2Bus csi2{};
    const uint64_t rp1_dma = 0x1012345670ULL; /* phys 0x12345670 | 0x10_0000_0000 */
    const uint32_t stride = compute_csi_packed_stride(1640u, 10u);
    assert(stride == 2048u + 64u); /* 1640*5/4 = 2050 -> aligned up to 64B = 2112 */
    const uint32_t frame_sz = stride * 1232u;
    csi2_program_dma_buffer(csi2, 0u, rp1_dma, stride, frame_sz);
    assert(csi2.writes.size() == 4u);
    assert(csi2.writes[0] == std::make_pair(csi2_ch_stride(0u), stride >> 4));
    assert(csi2.writes[1] == std::make_pair(csi2_ch_length(0u), frame_sz >> 4));
    assert(csi2.writes[2] == std::make_pair(csi2_ch_addr1(0u), 0x1u));
    assert(csi2.writes[3] == std::make_pair(csi2_ch_addr0(0u), 0x01234567u));

    constexpr uint32_t ctrl = 0x20009581u;
    static_assert(csi2_capture_word(kMipiDtRaw10) == ctrl);
    static_assert(csi2_capture_word(kMipiDtRaw12) == 0x20009601u);

    /* Verify csi2_start_channel_and_arm writes CH_CTRL BEFORE ADDR0 latch! */
    csi2.writes.clear();
    const uint32_t armed_ctrl = csi2_start_channel_and_arm(
        csi2, 0u, kMipiDtRaw10,
        1640u, 1232u, rp1_dma, stride, frame_sz);
    assert(armed_ctrl == ctrl);
    assert(csi2.writes.size() == 7u);
    assert(csi2.writes[0] == std::make_pair(csi2_ch_comp_ctrl(0u), 0u));
    assert(csi2.writes[1] == std::make_pair(csi2_ch_frame_size(0u), (1232u << 16) | 1640u));
    assert(csi2.writes[2] == std::make_pair(csi2_ch_ctrl(0u), ctrl));
    assert(csi2.writes[3] == std::make_pair(csi2_ch_stride(0u), stride >> 4));
    assert(csi2.writes[4] == std::make_pair(csi2_ch_length(0u), frame_sz >> 4));
    assert(csi2.writes[5] == std::make_pair(csi2_ch_addr1(0u), 0x1u));
    assert(csi2.writes[6] == std::make_pair(csi2_ch_addr0(0u), 0x01234567u));

    /* Both low-address commits must target the selected channel. */
    for (unsigned channel : {0u, 1u}) {
        csi2.writes.clear();
        csi2_stop_channel(csi2, channel);
        assert(csi2.writes.size() == 3);
        assert(csi2.writes.front() == std::make_pair(csi2_ch_ctrl(channel), 8u));
        for (size_t i = 1; i < csi2.writes.size(); ++i)
            assert(csi2.writes[i] == std::make_pair(csi2_ch_addr0(channel), 0u));
    }
    printf("[PASS] test_dphy_and_csi2\n");
}

/* =========================================================================
 * Test (d): Conversion of packed RGGB10 to 2vuy video at half size
 * ========================================================================= */
void fill_rggb10_packed_patch(std::vector<uint8_t> &raw, uint32_t stride,
                              uint32_t w, uint32_t h,
                              uint8_t r8, uint8_t g8, uint8_t b8) {
    raw.assign(static_cast<size_t>(stride) * h, 0u);
    for (uint32_t y = 0; y < h; ++y) {
        uint8_t *row = raw.data() + y * stride;
        const bool even_y = (y & 1u) == 0u;
        for (uint32_t x = 0; x < w; x += 4u) {
            const uint32_t grp = (x >> 2) * 5u;
            if (even_y) {
                /* R Gr R Gr */
                row[grp + 0u] = r8;
                row[grp + 1u] = g8;
                row[grp + 2u] = r8;
                row[grp + 3u] = g8;
            } else {
                /* Gb B Gb B */
                row[grp + 0u] = g8;
                row[grp + 1u] = b8;
                row[grp + 2u] = g8;
                row[grp + 3u] = b8;
            }
            row[grp + 4u] = 0u; /* LSBs */
        }
    }
}

void test_bayer_debayer() {
    struct ColorCase {
        const char *name;
        uint8_t r, g, b;
    };
    const ColorCase cases[] = {
        { "black", 0u,   0u,   0u   },
        { "white", 255u, 255u, 255u },
        { "red",   255u, 0u,   0u   },
        { "green", 0u,   255u, 0u   },
        { "blue",  0u,   0u,   255u },
        { "gray",  128u, 128u, 128u },
    };

    const uint32_t src_w = 16u, src_h = 8u;
    const uint32_t src_stride = compute_csi_packed_stride(src_w, 10u);
    std::vector<uint8_t> raw;
    std::vector<uint8_t> video((src_w / 2u) * 2u * (src_h / 2u), 0u);
    const Balance unity{256u, 256u};

    for (const auto &c : cases) {
        fill_rggb10_packed_patch(raw, src_stride, src_w, src_h, c.r, c.g, c.b);
        uint8_t exp_y, exp_u, exp_v;
        rgb8_to_bt601(c.r, c.g, c.b, exp_y, exp_u, exp_v);

        IspStats stats{};
        assert(convert_half({raw.data(), src_stride, src_w, src_h}, unity, video.data(), src_w, stats));
        for (size_t i = 0; i < video.size(); i += 4u) {
            assert(video[i + 0u] == exp_u);
            assert(video[i + 1u] == exp_y);
            assert(video[i + 2u] == exp_v);
            assert(video[i + 3u] == exp_y);
        }
    }

    /* Invalid geometry / null pointer guards */
    IspStats none{};
    assert(!convert_half({nullptr, src_stride, src_w, src_h}, unity, video.data(), src_w, none));
    assert(!convert_half({raw.data(), src_stride, 6u, src_h}, unity, video.data(), src_w, none));
    assert(!convert_full({raw.data(), src_stride, src_w, 3u}, unity, video.data(), src_w * 2u, none));
    assert(!convert_full({raw.data(), src_stride, src_w, src_h}, unity, video.data(), src_w, none));
    printf("[PASS] test_bayer_debayer\n");
}

/* =========================================================================
 * Test (e): Conversion at full size, automatic exposure and white balance
 * ========================================================================= */
void test_full_size_and_exposure() {
    const uint32_t w = 64u, h = 32u;
    const uint32_t stride = compute_csi_packed_stride(w, 10u);
    std::vector<uint8_t> raw;
    std::vector<uint8_t> video(w * h * 2u, 0u);
    IspStats stats{};

    /* 1. A neutral gray stays neutral */
    fill_rggb10_packed_patch(raw, stride, w, h, 100u, 100u, 100u);
    const RawFrame frame{raw.data(), stride, w, h};
    assert(convert_full(frame, {256u, 256u}, video.data(), w * 2u, stats));
    assert(stats.samples > 0u);
    assert(stats.mean_r == 100u && stats.mean_g == 100u && stats.mean_b == 100u);
    uint8_t exp_y, exp_u, exp_v;
    rgb8_to_bt601(100u, 100u, 100u, exp_y, exp_u, exp_v);
    assert(stats.mean_y == exp_y);
    for (size_t i = 0; i < video.size(); i += 4u)
        assert(video[i] == exp_u && video[i + 1u] == exp_y && video[i + 2u] == exp_v && video[i + 3u] == exp_y);

    /* The white balance turns a tinted gray into the same one. The half-size picture gets
     * the same colors and measures the same scene. */
    fill_rggb10_packed_patch(raw, stride, w, h, 60u, 100u, 80u);
    const RawFrame tinted{raw.data(), stride, w, h};
    IspStats half{};
    std::vector<uint8_t> small(w * h / 2u, 0u);
    assert(convert_full(tinted, {427u, 320u}, video.data(), w * 2u, stats));
    assert(convert_half(tinted, {427u, 320u}, small.data(), w, half));
    assert(half.samples == stats.samples && half.mean_y == stats.mean_y);
    assert(half.mean_r == 60u && half.mean_g == 100u && half.mean_b == 80u);
    for (size_t i = 0; i < small.size(); ++i) assert(small[i] == video[i % 4u]);
    assert(small[0] == exp_u && small[1] == exp_y && small[2] == exp_v);

    /* 2. AE dark scene -> ramps exposure up, then ramps gain up */
    AeAwbController ctrl{};
    ctrl.reset(1763u);
    const uint32_t exp0 = ctrl.exposure_lines;
    IspStats dark{20u, 20u, 20u, 20u, 100u};
    bool exp_ch = false, gain_ch = false;
    for (uint32_t f = 0; f < 40u; ++f) {
        (void)ctrl.update(dark, 1763u, exp_ch, gain_ch);
    }
    assert(ctrl.exposure_lines > exp0);
    assert(ctrl.exposure_lines == 1759u);
    assert(ctrl.gain_x256 > 256u);

    /* 3. AE bright scene -> lowers gain first, then lowers exposure */
    IspStats bright{230u, 230u, 230u, 230u, 100u};
    for (uint32_t f = 0; f < 80u; ++f) {
        (void)ctrl.update(bright, 1763u, exp_ch, gain_ch);
    }
    assert(ctrl.gain_x256 == 256u);
    assert(ctrl.exposure_lines < exp0);

    /* 4. AE deadband stability: scene at target luma causes ZERO changes */
    const uint32_t stable_exp = ctrl.exposure_lines;
    const uint32_t stable_gain = ctrl.gain_x256;
    IspStats neutral{118u, 118u, 118u, 118u, 100u};
    for (uint32_t f = 0; f < 20u; ++f) {
        assert(!ctrl.update(neutral, 1763u, exp_ch, gain_ch));
        assert(!exp_ch && !gain_ch);
    }
    assert(ctrl.exposure_lines == stable_exp && ctrl.gain_x256 == stable_gain);

    /* 5. Gray-World AWB: reddish scene lowers r_gain_x256 and raises b_gain_x256 smoothly */
    ctrl.reset(1763u);
    IspStats warm{160u, 110u, 70u, 118u, 100u};
    for (uint32_t f = 0; f < 30u; ++f) {
        (void)ctrl.update(warm, 1763u, exp_ch, gain_ch);
    }
    assert(ctrl.r_gain_x256 < 256u && ctrl.r_gain_x256 >= 128u);
    assert(ctrl.b_gain_x256 > 256u && ctrl.b_gain_x256 <= 640u);
    printf("[PASS] test_full_size_and_exposure (r_gain=%u b_gain=%u)\n",
           ctrl.r_gain_x256, ctrl.b_gain_x256);
}

/* The picture in the reader's hands must never be the next one to fill. */
void test_frame_ring() {
    CamFrameRing ring{};
    ring.start();
    assert(ring.filling == 0u && ring.newest == CamFrameRing::kNone);
    for (uint32_t frame = 0; frame < 200u; ++frame) {
        const uint32_t done = ring.filling;
        const uint32_t next = ring.complete();
        assert(ring.newest == done && next < CamFrameRing::kBuffers);
        assert(next != ring.newest && next != ring.reading);
        /* The reader takes a picture at uneven intervals, sometimes twice in a row. */
        if (frame % 5u == 0u || frame % 7u == 0u) {
            assert(ring.read() == done);
            assert(ring.filling != ring.reading);
        }
        if (frame == 100u) {
            ring.start();
            assert(ring.filling != ring.reading && ring.newest == CamFrameRing::kNone);
        }
    }
    printf("[PASS] test_frame_ring\n");
}

/* =========================================================================
 * Test (f): What macOS's camera service asks for
 * ========================================================================= */
void test_video_properties() {
    using namespace video;
    const Identity camera{"CAM0", "562E3416-A2C1-40BB-945E-EE025C376693", "A386C565-9AA0-47BB-8E99-56EF96016C3D"};
    Value value;
    const auto read = [&](uint32_t object, const char (&selector)[5], const char (&scope)[5] = "glob", uint32_t element = 0u) {
        return read_property(camera, 1u, {object, code(selector), code(scope), element}, value);
    };
    const auto is_object = [&](uint32_t id) { return value.count == 4u && !memcmp(value.bytes, &id, 4u); };

    static_assert(kConnection == 0x43566964u && code("2vuy") == 0x32767579u);
    assert(read(kDriver, "dev#") && is_object(kDevice));
    assert(read(kDevice, "stm#", "inpt") && is_object(kStream));
    assert(read(kDevice, "stm#", "outp") && value.count == 0u); /* must be empty, not missing */
    assert(read(kDevice, "ctrl") && value.count == 0u);
    assert(!read(kDevice, "stm#") && !read(kDevice, "zzzz") && !read(9u, "dev#") && !read(kDriver, "dev#", "glob", 1u));

    /* As IOCFSerialize writes the string "CAM0" in binary form */
    const uint8_t name[] = {0xd3, 0, 0, 0, 4, 0, 0, 0x89, 'C', 'A', 'M', '0'};
    for (const uint32_t object : {kDevice, kStream}) /* the host aborts without either */
        assert(read(object, "lnam") && value.count == sizeof name && !memcmp(value.bytes, name, sizeof name));
    Value padded;
    padded.count = 0u;
    padded.add("abc");
    assert(padded.count == 12u && padded.bytes[4] == 3u && padded.bytes[10] == 'c' && padded.bytes[11] == 0u);
    assert(read(kDevice, "uid ") && value.count == 44u && read(kStream, "suid") && value.count == 44u);

    assert(read(kStream, "pfta") && value.count == 96u && !memcmp(value.bytes, kFormat, 96u));
    assert(read(kStream, "pft ") && value.count == 48u && !memcmp(value.bytes, &kFormat[1], 48u));
    const double rate = 30.0;
    assert(!memcmp(&kFormat[0].frame_rate, &rate, 8u));

    /* A change names one of the formats exactly. */
    struct { uint64_t qualifier, size; Format format; } change{0u, sizeof(Format), kFormat[1]};
    static_assert(sizeof change == 64u);
    uint32_t format = 7u;
    assert(parse_format(&change, sizeof change, format) && format == 1u);
    change.format.width = 800u;
    assert(!parse_format(&change, sizeof change, format) && !parse_format(&change, 63u, format));
    assert(!parse_format(nullptr, sizeof change, format));
    change = {8u, sizeof(Format), kFormat[0]};
    assert(!parse_format(&change, sizeof change, format));
    assert(settable({kStream, code("pft "), code("glob"), 0u}) && !settable({kStream, code("pfta"), code("glob"), 0u}));
    printf("[PASS] test_video_properties\n");
}

void test_video_buffers() {
    using namespace video;
    Queue to_host{}, from_host{};
    Buffers buffers{};
    buffers.to_host = &to_host;
    buffers.from_host = &from_host;
    buffers.reset();
    const auto give_back = [&](uint32_t buffer) {
        from_host.entry[from_host.tail].buffer = buffer;
        from_host.tail = (from_host.tail + 1u) % Queue::kEntries;
    };
    /* Many rounds, so that both queues wrap around */
    for (uint32_t round = 0; round < 23u; ++round) {
        for (uint32_t i = 0; i < kPictures; ++i) {
            const uint32_t buffer = buffers.free();
            assert(buffer == i && buffers.send(buffer, 100u + i));
            const auto &entry = to_host.entry[to_host.head];
            assert(entry.buffer == i && entry.data_bytes == 100u + i && entry.control_bytes == kControlBytes);
            to_host.head = (to_host.head + 1u) % Queue::kEntries;
        }
        /* The host holds everything: nothing may be overwritten. */
        assert(buffers.free() == Buffers::kNone && buffers.reclaim() == 0u);
        give_back(2u);
        assert(buffers.reclaim() == 1u && buffers.free() == 2u);
        give_back(0u);
        give_back(3u);
        give_back(1u);
        assert(buffers.reclaim() == 3u && buffers.out == 0u && from_host.head == from_host.tail);
    }
    /* A host that reads nothing fills its queue, and one that writes nonsense changes nothing. */
    buffers.reset();
    for (uint32_t i = 0; i < kPictures; ++i) assert(buffers.send(i, 1u));
    assert(!buffers.send(0u, 1u));
    give_back(77u);
    assert(buffers.reclaim() == 0u && buffers.free() == Buffers::kNone);
    from_host.tail = 1000u;
    assert(buffers.reclaim() == 0u);
    printf("[PASS] test_video_buffers\n");
}

}  // namespace

int main() {
    test_dw_i2c_framing();
    test_sensor_probe_and_imx219();
    test_dphy_and_csi2();
    test_bayer_debayer();
    test_full_size_and_exposure();
    test_frame_ring();
    test_video_properties();
    test_video_buffers();
    printf("[ALL PASS] RP1 CSI-2 camera host unit tests (8/8) succeeded!\n");
    return 0;
}
