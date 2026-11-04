/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  GPS timepulse (PPS) input.

  The receiver's timepulse (1Hz, rising edge on the GPS second) is wired
  to a GPIO (GPS_PPS_PIN). Each edge is timestamped in the interrupt and
  matched to the whole UTC second it marks, giving an exact mapping from
  the local clock (AP_HAL::micros64) to UTC. The local clock rate is
  measured edge to edge so timestamps between edges are interpolated with
  the crystal's actual drift.
 */

#include "AP_GPS.h"

#if AP_GPS_PPS_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL &hal;

// an edge-to-edge interval further than this from 1s is not a valid pulse
static constexpr float PPS_MAX_INTERVAL_ERROR_US = 1000;
// without an edge for this long the mapping is no longer trusted
static constexpr uint32_t PPS_LOCK_TIMEOUT_US = 1500000;

void AP_GPS::pps_irq(uint8_t pin, bool high, uint32_t timestamp_us)
{
    pps.irq_us = timestamp_us;
    pps.irq_count++;
}

// widen a recent 32 bit AP_HAL::micros() value to 64 bits
static uint64_t micros32_to_64(uint32_t t_us)
{
    const uint64_t now_us = AP_HAL::micros64();
    return now_us - uint32_t(uint32_t(now_us) - t_us);
}

void AP_GPS::update_pps()
{
    const int8_t pin = _pps_pin.get();
    if (pin != pps.pin) {
        if (pps.attached) {
            IGNORE_RETURN(hal.gpio->detach_interrupt(pps.pin));
            pps.attached = false;
        }
        pps.pin = pin;
        pps.good_edges = 0;
        if (pin >= 0) {
            hal.gpio->pinMode(pin, HAL_GPIO_INPUT);
            pps.attached = hal.gpio->attach_interrupt(
                pin,
                FUNCTOR_BIND_MEMBER(&AP_GPS::pps_irq, void, uint8_t, bool, uint32_t),
                AP_HAL::GPIO::INTERRUPT_RISING);
            if (!pps.attached) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GPS: PPS failed to attach to pin %d", pin);
            }
        }
        pps.seen_count = pps.irq_count;
    }
    if (!pps.attached) {
        return;
    }

    if (pps.irq_count == pps.seen_count) {
        if (pps.good_edges > 0 && AP_HAL::micros64() - pps.edge_local_us > PPS_LOCK_TIMEOUT_US) {
            pps.good_edges = 0;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GPS: PPS lost");
        }
        return;
    }

    void *irqstate = hal.scheduler->disable_interrupts_save();
    const uint32_t irq_us = pps.irq_us;
    const uint32_t count = pps.irq_count;
    hal.scheduler->restore_interrupts(irqstate);
    const bool missed_edges = (count - pps.seen_count) != 1;
    pps.seen_count = count;

    const uint64_t edge_local_us = micros32_to_64(irq_us);

    // GPS time is known to well under 0.5s here (message latency), and the
    // pulse marks the top of a GPS second, so round to the nearest second.
    // UTC and GPS seconds share the same boundaries.
    const uint64_t gps_now_us = time_epoch_usec(primary_instance);
    if (status(primary_instance) < GPS_OK_FIX_3D || gps_now_us == 0) {
        pps.good_edges = 0;
        return;
    }
    const uint64_t edge_est_us = gps_now_us - (AP_HAL::micros64() - edge_local_us);
    const uint64_t edge_utc_us = ((edge_est_us + 500000ULL) / 1000000ULL) * 1000000ULL;

    float interval_err_us = 0;
    if (pps.good_edges > 0 && !missed_edges && edge_utc_us == pps.edge_utc_us + 1000000ULL) {
        const float interval_us = edge_local_us - pps.edge_local_us;
        if (fabsf(interval_us - 1.0e6f) < PPS_MAX_INTERVAL_ERROR_US) {
            if (pps.good_edges == 1) {
                pps.local_us_per_s = interval_us;
            } else {
                interval_err_us = interval_us - pps.local_us_per_s;
                // crystal drift changes slowly; filter out interrupt latency jitter
                pps.local_us_per_s += 0.2f * interval_err_us;
            }
            if (pps.good_edges == 1) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS: PPS locked");
            }
            pps.good_edges = MIN(pps.good_edges + 1, 255);
        } else {
            pps.good_edges = 1;
        }
    } else {
        pps.good_edges = 1;
    }
    pps.edge_local_us = edge_local_us;
    pps.edge_utc_us = edge_utc_us;

#if HAL_LOGGING_ENABLED
// @LoggerMessage: PPS
// @Description: GPS timepulse (PPS) edge
// @Field: TimeUS: Time since system startup of the PPS edge
// @Field: UTC: UTC time (UNIX epoch) of the PPS edge
// @Field: Per: filtered local clock microseconds per GPS second
// @Field: Err: this interval minus the filtered period (interrupt jitter)
// @Field: N: consecutive good edges (2 or more means locked)
    AP::logger().WriteStreaming("PPS", "TimeUS,UTC,Per,Err,N", "s-ss-", "F-FF-", "QQffB",
                                edge_local_us,
                                edge_utc_us,
                                pps.local_us_per_s,
                                interval_err_us,
                                pps.good_edges);
#endif
}

uint8_t AP_GPS::pps_status() const
{
    if (!pps.attached) {
        return 0;
    }
    return pps.good_edges >= 2 ? 2 : 1;
}

bool AP_GPS::pps_local_to_utc_usec(uint64_t local_us, uint64_t &utc_us) const
{
    if (pps_status() != 2) {
        return false;
    }
    const int64_t dt_us = int64_t(local_us - pps.edge_local_us);
    if (dt_us > PPS_LOCK_TIMEOUT_US || dt_us < -int64_t(PPS_LOCK_TIMEOUT_US)) {
        return false;
    }
    utc_us = pps.edge_utc_us + int64_t(dt_us * (1.0e6 / pps.local_us_per_s));
    return true;
}

#endif  // AP_GPS_PPS_ENABLED
