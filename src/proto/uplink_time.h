/*

    Simple Satellite Operations  uplink_time.h

    How long one telecommand burst occupies the transmitter, end to end,
    so the auto-telecommand run (src/ui/auto_tcmd.c) and the mission
    planner's uplink-time check use the same arithmetic. It mirrors the
    framing and the fixed timing in tx_burst.c's build_iq / tx_burst_run:

      frame_bytes = prefill(32) + ASM(4) + Golay(3)
                    + csp_hdr(4) + payload + hmac(4) + rs_parity(32)
                    + tailfill(1)
                  = 80 + payload

      burst_s     = start_delay(0.5)            // UHD timed-start lead
                    + preroll_s                 // modulated 0xAA carrier
                    + frame_bytes * 8 / bit_rate
                    + postroll(0.050)

    The start lead matters: tx_burst_run schedules the burst 0.5 s ahead
    and blocks until it completes, so each send is inhibited for the
    whole span -- leaving it out is most of the per-burst underestimate.

    Copyright (C) 2026  Johnathan K Burchill

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.
*/

#ifndef UPLINK_TIME_H
#define UPLINK_TIME_H

#include <stddef.h>

static inline double tcmd_burst_seconds(size_t payload_len, double preroll_s)
{
    const double start_delay_s = 0.500;   // tx_burst.c start_delay_s
    const double postroll_s    = 0.050;   // tx_burst.c postroll_ms
    const double bit_rate      = 9600.0;
    size_t frame_bytes = 80 + payload_len;
    return start_delay_s + preroll_s
         + ((double)(frame_bytes * 8) / bit_rate) + postroll_s;
}

#endif // UPLINK_TIME_H
