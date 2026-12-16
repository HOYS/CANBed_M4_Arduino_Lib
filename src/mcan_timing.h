/**
 * @file mcan_timing.h
 * @brief Bit timing calculation for the M_CAN controller (SAME51).
 *
 * Hardware independent so it can be unit tested on a host.
 *
 * A bit is Sync_Seg (1 TQ) + TSEG1 (Prop_Seg + Phase_Seg1) + TSEG2
 * (Phase_Seg2). One TQ is `brp` CAN core clock cycles. The sample point sits
 * after Sync_Seg + TSEG1.
 *
 * SJW is always set to Phase_Seg2. The CANBed M4 has no crystal, so its CAN
 * clock can be several thousand ppm off; a small SJW would make the bus fail
 * at that error. See docs/bit-timing.md.
 */
#ifndef _MCAN_TIMING_H_
#define _MCAN_TIMING_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Limits of one bit timing register, in TQ / clock cycles (not the
 * "minus one" register encoding). */
struct mcan_timing_limits {
    uint16_t brp_max;    /* prescaler 1..brp_max */
    uint16_t tseg1_min;
    uint16_t tseg1_max;
    uint8_t  tseg2_min;
    uint8_t  tseg2_max;
    uint8_t  sjw_max;
    uint8_t  tq_min;     /* fewest TQ per bit accepted by the calculation */
};

/* SAME51 NBTP: NBRP 9 bits, NTSEG1 1..255 (2..256 TQ), NTSEG2 7 bits, NSJW 7 bits */
extern const struct mcan_timing_limits MCAN_NOMINAL_LIMITS;
/* SAME51 DBTP: DBRP 5 bits, DTSEG1 5 bits, DTSEG2 4 bits, DSJW 4 bits */
extern const struct mcan_timing_limits MCAN_DATA_LIMITS;

/* A bit timing, in TQ / clock cycles (subtract 1 for the register fields). */
struct mcan_bit_timing {
    uint16_t brp;
    uint16_t tseg1;
    uint8_t  tseg2;
    uint8_t  sjw;
    uint32_t actual_rate;     /* bit/s these settings produce at the given clock */
    int32_t  rate_err_ppm;    /* (actual - requested) / requested */
    uint16_t sample_point_pm; /* sample point achieved, per mille */
};

/* Largest bit rate error accepted, in ppm. It adds to the clock error, so
 * it is kept well below the oscillator tolerance. */
#define MCAN_TIMING_MAX_RATE_ERR_PPM 1000

/**
 * Find bit timing for `rate` from a CAN core clock of `clk_hz`.
 * Picks the smallest bit rate error, then the sample point closest to
 * `sample_point_pm` (per mille, e.g. 800 = 80%), then the smallest prescaler.
 * SJW is set to min(TSEG2, TSEG1, sjw_max).
 * @return true if a setting within MCAN_TIMING_MAX_RATE_ERR_PPM exists.
 */
bool mcan_calc_bit_timing(uint32_t clk_hz, uint32_t rate, uint16_t sample_point_pm,
                          const struct mcan_timing_limits *lim,
                          struct mcan_bit_timing *out);

/**
 * Check given quanta against the register limits and fill in the derived
 * fields (actual rate, error, sample point). Used for manual timing.
 * @return false if any value is outside `lim`.
 */
bool mcan_bit_timing_from_quanta(uint32_t clk_hz, uint32_t rate, uint16_t brp,
                                 uint16_t tseg1, uint8_t tseg2, uint8_t sjw,
                                 const struct mcan_timing_limits *lim,
                                 struct mcan_bit_timing *out);

/**
 * ISO 11898-1 oscillator tolerance of a timing, in ppm:
 * min( min(PS1,PS2) / (2*(13*NBT - PS2)), SJW / (20*NBT) ).
 * TSEG1 stands in for PS1 because M_CAN does not split Prop_Seg from
 * Phase_Seg1; with SJW = PS2 the PS2 term is the limiting one.
 */
uint32_t mcan_osc_tolerance_ppm(const struct mcan_bit_timing *t);

#ifdef __cplusplus
}
#endif

#endif /* _MCAN_TIMING_H_ */
