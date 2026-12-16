/**
 * @brief      The main class for SAME51 Canbus.
 * @details    Lots of extra SAMC21 remanants
 */

#include "same51_can.h"
#include "Arduino.h"

/* CAN core clock candidates. Both come from the DFLL on the CANBed M4
 * (GCLK1 directly, GCLK2 through DPLL1), so they share its accuracy; they
 * differ in which bit rates divide evenly (48 MHz: 750k/1.5M/3M data,
 * 100 MHz: 2.5M/5M data). */
#ifndef VARIANT_GCLK1_FREQ
#define VARIANT_GCLK1_FREQ (48000000UL)
#endif
#ifndef VARIANT_GCLK2_FREQ
#define VARIANT_GCLK2_FREQ (100000000UL)
#endif

struct CanClockOption {
    uint32_t hz;
    uint32_t pchctrl_gen;
};

/* In order of preference when both give the same bit rate error */
static const CanClockOption kCanClocks[] = {
    {VARIANT_GCLK2_FREQ, GCLK_PCHCTRL_GEN_GCLK2},
    {VARIANT_GCLK1_FREQ, GCLK_PCHCTRL_GEN_GCLK1},
};

/* Nominal / data bit rates for the CAN_125K_500K .. CAN_1000K_5M constants */
struct CanFdSpeed {
    uint32_t nominal;
    uint32_t data;
};

static const CanFdSpeed kFdSpeeds[] = {
    {0, 0},
    {125000, 500000},                                       /* CAN_125K_500K */
    {250000, 500000}, {250000, 750000}, {250000, 1000000},  /* CAN_250K_500K..1M */
    {250000, 1500000}, {250000, 2000000}, {250000, 3000000},
    {250000, 4000000},                                      /* ..CAN_250K_4M */
    {500000, 1000000}, {500000, 2000000}, {500000, 3000000},
    {500000, 4000000},                                      /* CAN_500K_1M..4M */
    {1000000, 4000000}, {1000000, 2000000}, {1000000, 2500000},
    {1000000, 3000000}, {1000000, 3250000}, {1000000, 4500000},
    {1000000, 5000000},                                     /* CAN_1000K_4M..5M */
};

static uint32_t abs_ppm(int32_t ppm)
{
    return ppm < 0 ? (uint32_t)-ppm : (uint32_t)ppm;
}

void SAME51_CAN::setSamplePoint(uint16_t nominal_pm, uint16_t data_pm)
{
    _sp_pm = nominal_pm;
    _sp_fd_pm = data_pm;
}

/**
* @brief Starts Canbus communication using the supplied paramaters
*
* @param speedset bit rate in bit/s (CAN_125KBPS, ...). In
*                 MCAN_MODE_EXT_LEN_CONST_RATE the data phase uses it too.
* @return CAN_OK or CAN_FAIL (e.g. a bit rate the CAN clock cannot produce)
*/
uint8_t SAME51_CAN::begin(uint8_t idmodeset, uint32_t speedset, enum mcan_can_mode canmode)
{
    return init(idmodeset, speedset, speedset, canmode, false);
}

uint8_t SAME51_CAN::begin_fd(uint8_t idmodeset, uint32_t speedset, enum mcan_can_mode canmode)
{
    if (speedset == 0 || speedset >= sizeof(kFdSpeeds) / sizeof(kFdSpeeds[0])) {
        return CAN_FAIL;
    }
    return init(idmodeset, kFdSpeeds[speedset].nominal, kFdSpeeds[speedset].data, canmode, true);
}

uint8_t SAME51_CAN::begin_fd(uint8_t idmodeset, uint32_t nominal_bps, uint32_t data_bps,
                             enum mcan_can_mode canmode)
{
    return init(idmodeset, nominal_bps, data_bps, canmode, true);
}

uint8_t SAME51_CAN::init(uint8_t idmodeset, uint32_t nominal_bps, uint32_t data_bps,
                         enum mcan_can_mode canmode, bool fd)
{
    uint8_t ret;

    _clock_hz = 0;
    if (fd) {
        flg_fd = (canmode == MCAN_MODE_EXT_LEN_CONST_RATE) || (canmode == MCAN_MODE_EXT_LEN_DUAL_RATE);
    } else {
        flg_fd = (canmode == MCAN_MODE_EXT_LEN_CONST_RATE);
    }

    rx_ded_buffer_data = false;
    _canid = ID_CAN0;
    _cantx = 22;
    _canrx = 23;
    _group = 0;
    _idmode = idmodeset;

    if ((_canid != ID_CAN0)) {
        return CAN_FAIL;  // Don't know what this is
    }

    /* Pick the CAN clock that produces the requested rates most exactly */
    const uint16_t sp = _sp_pm ? _sp_pm : MCAN_DEFAULT_SAMPLE_POINT_PM;
    const uint16_t sp_fd = _sp_fd_pm ? _sp_fd_pm : MCAN_DEFAULT_SAMPLE_POINT_FD_PM;
    const CanClockOption *clock = NULL;
    uint32_t best_err = 0;
    for (const CanClockOption &opt : kCanClocks) {
        struct mcan_bit_timing t;
        if (!mcan_calc_bit_timing(opt.hz, nominal_bps, sp, &MCAN_NOMINAL_LIMITS, &t)) {
            continue;
        }
        uint32_t err = abs_ppm(t.rate_err_ppm);
        if (flg_fd) {
            if (!mcan_calc_bit_timing(opt.hz, data_bps, sp_fd, &MCAN_DATA_LIMITS, &t)) {
                continue;
            }
            if (abs_ppm(t.rate_err_ppm) > err) {
                err = abs_ppm(t.rate_err_ppm);
            }
        }
        if (clock == NULL || err < best_err) {
            clock = &opt;
            best_err = err;
        }
    }
    if (clock == NULL) {
        return CAN_FAIL;  // no CAN clock can produce these bit rates
    }
    _clock_hz = clock->hz;

    struct mcan_config mcan_cfg;
    memset(&mcan_cfg, 0, sizeof(mcan_cfg));
    mcan_cfg.id = _canid;
    mcan_cfg.regs = CAN0;
    mcan_cfg.msg_ram = mcan_msg_ram;
    mcan_cfg.array_size_filt_std = RAM_ARRAY_SIZE_FILT_STD;
    mcan_cfg.array_size_filt_ext = RAM_ARRAY_SIZE_FILT_EXT;
    mcan_cfg.fifo_size_rx0 = RAM_FIFO_SIZE_RX0;
    mcan_cfg.fifo_size_rx1 = 0;
    mcan_cfg.array_size_rx = RAM_ARRAY_SIZE_RX;
    mcan_cfg.fifo_size_tx_evt = 0;
    mcan_cfg.array_size_tx = RAM_ARRAY_SIZE_TX;
    mcan_cfg.fifo_size_tx = RAM_FIFO_SIZE_TX;
    mcan_cfg.buf_size_rx_fifo0 = 64;
    mcan_cfg.buf_size_rx_fifo1 = 0;
    mcan_cfg.buf_size_rx = 64;
    mcan_cfg.buf_size_tx = 64;
    /* quanta_prescale / quanta_prescale_fd stay 0: timing is calculated */
    mcan_cfg.bit_rate = nominal_bps;
    mcan_cfg.bit_rate_fd = data_bps;
    mcan_cfg.clock_hz = clock->hz;
    mcan_cfg.sample_point_pm = sp;
    mcan_cfg.sample_point_fd_pm = sp_fd;

    PORT->Group[_group].DIRSET.reg = (1 << _cantx);
    PORT->Group[_group].DIRCLR.reg = (1 << _canrx);
    PORT->Group[_group].PINCFG[_cantx].reg = PORT_PINCFG_INEN | PORT_PINCFG_PMUXEN;
    PORT->Group[_group].PINCFG[_canrx].reg = PORT_PINCFG_INEN | PORT_PINCFG_PMUXEN;
    PORT->Group[_group].PMUX[_cantx / 2].reg = PORT_PMUX_PMUXE(8 /* CAN0 I */) | PORT_PMUX_PMUXO(8 /* CAN0 I */); /* have to write odd and even at once */ //SAME51G19A appears to use 8
    switch (mcan_cfg.id) {
        case ID_CAN0:
            GCLK->PCHCTRL[CAN0_GCLK_ID].reg = GCLK_PCHCTRL_CHEN | clock->pchctrl_gen;
            MCLK->AHBMASK.reg |= MCLK_AHBMASK_CAN0;
            //NVIC_EnableIRQ(CAN0_IRQn);
            break;
        default:
            break;
    }
    if (!mcan_configure_msg_ram(&mcan_cfg, &mcan_msg_ram_size)) {
        return CAN_FAIL;
    }
    ret = mcan_initialize(&mcan, &mcan_cfg);
    if (ret != 0) {
        return CAN_FAIL;
    }
    mcan_set_tx_queue_mode(&mcan);
    if (_mode == MCP_LOOPBACK) {
        mcan_loopback_on(&mcan);
    } else {
        mcan_loopback_off(&mcan);
    }
    mcan_set_mode(&mcan, canmode);
    mcan_enable(&mcan);
    // MCP_ANY means filters don't matter
    if (_idmode == MCP_ANY) {
        init_Mask(FILTER_0, (CAN_EXT_MSG_ID | MSG_ID_ALLOW_ALL_MASK));
        init_Mask(FILTER_1, (CAN_STD_MSG_ID | MSG_ID_ALLOW_ALL_MASK));
    }
    if (mcan_is_enabled(&mcan)) {
        return CAN_OK;
    }
    return CAN_FAIL;
}


uint8_t SAME51_CAN::init_Mask(uint8_t num, uint8_t ext, uint32_t ulData)
{
    uint32_t id;
    if (ext) {
        id = 0x1fffffff;
        ulData &= id;
        id |= CAN_EXT_MSG_ID;
        if (ext >= mcan.cfg.array_size_filt_ext) {
            return MCP2515_FAIL;
        }
    } else {
        id = 0x7ff;
        ulData &= id;
        id |= CAN_STD_MSG_ID;
        if (ext >= mcan.cfg.array_size_filt_std) {
            return MCP2515_FAIL;
        }
    }
    mcan_filter_id_mask(&mcan, 0, num, id, ulData);
    return MCP2515_OK;
};              // Initilize Mask(s)

uint8_t SAME51_CAN::init_Mask(uint8_t num, uint32_t ulData)
{
    return init_Mask(num, ((ulData & CAN_EXT_MSG_ID) == CAN_EXT_MSG_ID), ulData);
};                          // Initilize Mask(s)

uint8_t SAME51_CAN::init_Filt(uint8_t num, uint8_t ext, uint32_t ulData)
{
    uint32_t mask;
    if (ext) {
        mask = 0x1fffffff;
        if (ext >= mcan.cfg.array_size_filt_ext) {
            return MCP2515_FAIL;
        }
    } else {
        mask = 0x7ff;
        if (ext >= mcan.cfg.array_size_filt_std) {
            return MCP2515_FAIL;
        }
    }
    ulData &= mask;
    mcan_filter_id_mask(&mcan, 0, num, ulData, mask);
    return MCP2515_OK;
};              // Initilize Filter(s)

uint8_t SAME51_CAN::init_Filt(uint8_t num, uint32_t ulData)
{
    return init_Filt(num, ((ulData & CAN_EXT_MSG_ID) == CAN_EXT_MSG_ID), ulData);
}; // Initilize Filter(s)

uint8_t SAME51_CAN::setMode(uint8_t opMode)
{
    if ((opMode == MCP_LOOPBACK) && (_mode != MCP_LOOPBACK)) {
        _mode = opMode;
        mcan_disable(&mcan);
        mcan_reconfigure(&mcan);
        mcan_loopback_on(&mcan);
        mcan_enable(&mcan);
    } else if ((opMode == MCP_NORMAL) && (_mode != MCP_NORMAL)) {
        _mode = opMode;
        mcan_disable(&mcan);
        mcan_reconfigure(&mcan);
        mcan_loopback_off(&mcan);
        mcan_enable(&mcan);
    } else {
        return MCP2515_FAIL;
    }
    return MCP2515_OK;
};                                        // Set operational mode

uint8_t SAME51_CAN::sendMsgBuf(uint32_t id, uint8_t ext, uint8_t len, uint8_t *buf)
{
    uint8_t ret = 0xff;
    if (!mcan_is_enabled(&mcan)) {
        return CAN_CTRLERROR;
    }
    if (ext) {
        id |= CAN_EXT_MSG_ID;
    }
    ret = mcan_enqueue_outgoing_msg(0, &mcan, id, len, buf);
    if (ret != 0xFF) {
        return CAN_OK;
    }
    return CAN_FAILTX;
};      // Send message to transmit buffer

uint8_t SAME51_CAN::sendMsgBuf(uint32_t id, uint8_t len, uint8_t *buf)
{
    return sendMsgBuf(id, 1, len, buf);
};                 // Send message to transmit buffer

uint8_t SAME51_CAN::sendFdMsgBuf(uint32_t id, uint8_t ext, uint8_t len, uint8_t *buf)
{
    uint8_t ret = 0xff;
    if (!mcan_is_enabled(&mcan)) {
        return CAN_CTRLERROR;
    }
    if (ext) {
        id |= CAN_EXT_MSG_ID;
    }
    ret = mcan_enqueue_outgoing_msg(1, &mcan, id, len, buf);
    if (ret != 0xFF) {
        return CAN_OK;
    }
    return CAN_FAILTX;
};      // Send message to transmit buffer

uint8_t SAME51_CAN::sendFdMsgBuf(uint32_t id, uint8_t len, uint8_t *buf)
{
    return sendFdMsgBuf(id, 1, len, buf);
};

uint8_t SAME51_CAN::readMsgBuf(uint32_t *id, uint8_t *ext, uint8_t *len, uint8_t *buf)
{
    struct mcan_msg_info msg;
    msg.data = buf;
    msg.data_len = 64;
    uint8_t fifo_entries;
    if (mcan_is_tx_complete(&mcan)) {
        mcan_clear_tx_flag(&mcan);
    }
    fifo_entries = mcan_dequeue_received_msg(&mcan, 0, &msg);
    if (fifo_entries > 0) {
        *id = mcan_get_id(msg.id);
        *len = msg.data_len;
        *ext = (msg.id & CAN_EXT_MSG_ID) == CAN_EXT_MSG_ID;
        return CAN_OK;
    }
    return CAN_NOMSG;
};   // Read message from receive buffer

uint8_t SAME51_CAN::readMsgBuf(uint32_t *id, uint8_t *len, uint8_t *buf)
{
    uint8_t ext;
    return readMsgBuf(id, &ext, len, buf);
};               // Read message from receive buffer

uint8_t SAME51_CAN::checkReceive(void)
{
    return (uint8_t)mcan_rx_fifo_data(&mcan, 0);
};                                           // Check for received data

uint8_t SAME51_CAN::checkError(void)
{
    return 0;
};                                             // Check for errors

uint8_t SAME51_CAN::getError(void)
{
    return 0;
};                                               // Check for errors

uint8_t SAME51_CAN::errorCountRX(void)
{
    return 0;
};                                           // Get error count

uint8_t SAME51_CAN::errorCountTX(void)
{
    return 0;
};                                           // Get error count

uint8_t SAME51_CAN::enOneShotTX(void)
{
    return 0;
};                                            // Enable one-shot transmission

uint8_t SAME51_CAN::disOneShotTX(void)
{
    return 0;
};                                           // Disable one-shot transmission

/*
void CAN0_Handler(void)
{
    // Serial.println("A");
    if (mcan_rx_array_data(&(use_object->mcan))) {
        mcan_clear_rx_array_flag(&(use_object->mcan));
        use_object->rx_ded_buffer_data = true;
        // Serial.println("Got a Packet 0!");
    }
}

*/


