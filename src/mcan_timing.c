/**
 * @file mcan_timing.c
 * @brief Bit timing calculation for the M_CAN controller. See mcan_timing.h
 *        and docs/bit-timing.md for the reasoning.
 */
#include "mcan_timing.h"

const struct mcan_timing_limits MCAN_NOMINAL_LIMITS = {
    /* brp_max */ 512, /* tseg1 */ 2, 256, /* tseg2 */ 1, 128, /* sjw_max */ 128, /* tq_min */ 8
};

const struct mcan_timing_limits MCAN_DATA_LIMITS = {
    /* brp_max */ 32, /* tseg1 */ 1, 32, /* tseg2 */ 1, 16, /* sjw_max */ 16, /* tq_min */ 5
};

bool mcan_bit_timing_from_quanta(uint32_t clk_hz, uint32_t rate, uint16_t brp,
                                 uint16_t tseg1, uint8_t tseg2, uint8_t sjw,
                                 const struct mcan_timing_limits *lim,
                                 struct mcan_bit_timing *out)
{
    if (clk_hz == 0 || rate == 0
        || brp < 1 || brp > lim->brp_max
        || tseg1 < lim->tseg1_min || tseg1 > lim->tseg1_max
        || tseg2 < lim->tseg2_min || tseg2 > lim->tseg2_max
        || sjw < 1 || sjw > lim->sjw_max)
        return false;

    const uint32_t tq = 1u + tseg1 + tseg2;
    /* Exact error |clk - brp*tq*rate| / (brp*tq*rate), not from a rounded rate */
    const uint64_t ideal = (uint64_t)brp * tq * rate;
    const uint64_t diff = clk_hz > ideal ? clk_hz - ideal : ideal - clk_hz;
    const int32_t err = (int32_t)((diff * 1000000u + ideal / 2) / ideal);

    out->brp = brp;
    out->tseg1 = tseg1;
    out->tseg2 = tseg2;
    out->sjw = sjw;
    out->actual_rate = (uint32_t)(((uint64_t)clk_hz + (uint64_t)brp * tq / 2)
                                  / ((uint64_t)brp * tq));
    out->rate_err_ppm = clk_hz > ideal ? err : -err;
    out->sample_point_pm = (uint16_t)((1000u * (1u + tseg1) + tq / 2) / tq);
    return true;
}

bool mcan_calc_bit_timing(uint32_t clk_hz, uint32_t rate, uint16_t sample_point_pm,
                          const struct mcan_timing_limits *lim,
                          struct mcan_bit_timing *out)
{
    bool found = false;
    uint32_t best_err = 0, best_sp_err = 0;
    const uint32_t tq_max = 1u + lim->tseg1_max + lim->tseg2_max;

    if (clk_hz == 0 || rate == 0 || sample_point_pm == 0 || sample_point_pm >= 1000)
        return false;

    for (uint32_t brp = 1; brp <= lim->brp_max; brp++) {
        /* TQ per bit closest to the requested rate for this prescaler */
        const uint64_t den = (uint64_t)brp * rate;
        const uint32_t tq = (uint32_t)(((uint64_t)clk_hz + den / 2) / den);
        if (tq < lim->tq_min)
            break;              /* larger prescalers only give fewer TQ */
        if (tq > tq_max)
            continue;

        /* Phase_Seg2 from the sample point, then fit into the register limits */
        int32_t tseg2 = (int32_t)((tq * (1000u - sample_point_pm) + 500u) / 1000u);
        if (tseg2 < lim->tseg2_min) tseg2 = lim->tseg2_min;
        if (tseg2 > lim->tseg2_max) tseg2 = lim->tseg2_max;
        int32_t tseg1 = (int32_t)tq - 1 - tseg2;
        if (tseg1 > lim->tseg1_max) {
            tseg1 = lim->tseg1_max;
            tseg2 = (int32_t)tq - 1 - tseg1;
        }
        if (tseg1 < lim->tseg1_min || tseg2 < lim->tseg2_min || tseg2 > lim->tseg2_max)
            continue;

        /* SJW = Phase_Seg2 (bounded by Phase_Seg1 and the register): this is
         * what keeps the oscillator tolerance at about (1 - SP) / 26. */
        uint32_t sjw = (uint32_t)tseg2;
        if (sjw > (uint32_t)tseg1) sjw = (uint32_t)tseg1;
        if (sjw > lim->sjw_max) sjw = lim->sjw_max;

        struct mcan_bit_timing t;
        if (!mcan_bit_timing_from_quanta(clk_hz, rate, (uint16_t)brp, (uint16_t)tseg1,
                                         (uint8_t)tseg2, (uint8_t)sjw, lim, &t))
            continue;
        const uint32_t err = (uint32_t)(t.rate_err_ppm < 0 ? -t.rate_err_ppm : t.rate_err_ppm);
        const uint32_t sp_err = t.sample_point_pm > sample_point_pm
            ? t.sample_point_pm - sample_point_pm : sample_point_pm - t.sample_point_pm;

        /* Strictly better only, so the smallest prescaler wins ties */
        if (!found || err < best_err || (err == best_err && sp_err < best_sp_err)) {
            *out = t;
            best_err = err;
            best_sp_err = sp_err;
            found = true;
        }
    }
    return found && best_err <= MCAN_TIMING_MAX_RATE_ERR_PPM;
}

uint32_t mcan_osc_tolerance_ppm(const struct mcan_bit_timing *t)
{
    const uint32_t nbt = 1u + t->tseg1 + t->tseg2;
    const uint32_t ps_min = t->tseg1 < t->tseg2 ? t->tseg1 : t->tseg2;
    const uint32_t df1 = (uint32_t)((uint64_t)ps_min * 1000000u / (2u * (13u * nbt - t->tseg2)));
    const uint32_t df2 = (uint32_t)((uint64_t)t->sjw * 1000000u / (20u * nbt));
    return df1 < df2 ? df1 : df2;
}
