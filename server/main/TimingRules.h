#pragma once

// Pure decision rules for timekeeping and NTP, kept free of ESP-IDF and Arduino
// dependencies so they can be unit-tested on a host machine.

#include <cstddef>
#include <cstdint>

namespace TimingRules {

// ---- NTP requests -----------------------------------------------------------

// The mode to answer an NTP packet of at least 48 bytes with, or 0 for no reply.
// Like ntpd and chrony, the server answers statelessly:
// - mode 3 (client), version 1-4: a mode 4 (server) reply.
// - mode 1 (symmetric active), version 1-4: a mode 2 (symmetric passive) reply,
//   without keeping any peer state. Windows w32time sends these when a server
//   is configured without the 0x8 (client mode) flag. ntpd answers version 1
//   here too, although NTPv1 had no mode field.
// - mode 0, version 1: an NTPv1 request. NTPv1 had no mode field (those bits
//   were reserved), so it gets a mode 4 reply like a client.
// Anything else (server replies, broadcasts, control and private packets, and
// mode 2 replies) gets no reply. That also keeps the server out of reply loops
// with other servers: none of the replies it sends is something it answers.
inline uint8_t ntp_reply_mode(const uint8_t *packet, size_t len) {
    if (packet == nullptr || len < 48) return 0;
    const uint8_t version = (packet[0] >> 3) & 0x07;
    const uint8_t mode = packet[0] & 0x07;
    if (mode == 3 && version >= 1 && version <= 4) return 4;
    if (mode == 1 && version >= 1 && version <= 4) return 2;
    if (mode == 0 && version == 1) return 4;
    return 0;
}

// ---- Serving state ----------------------------------------------------------

// The time (esp_timer us) up to which the clock counts as GNSS-disciplined: the
// last PPS edge that locked it, but no later than fix_valid_us after the receiver
// last reported a valid fix. Some receivers keep pulsing PPS from their own
// oscillator after losing the fix, so PPS alone doesn't prove the time is right.
// Returns 0 when either has never happened.
inline int64_t qualified_until_us(int64_t last_locked_edge_us, int64_t last_fix_us, int64_t fix_valid_us) {
    if (last_locked_edge_us <= 0 || last_fix_us <= 0) return 0;
    const int64_t fix_until = last_fix_us + fix_valid_us;
    return last_locked_edge_us < fix_until ? last_locked_edge_us : fix_until;
}

// ---- GNSS time acceptance -----------------------------------------------------

// Nearest whole second for a duration in microseconds, rounding halves away from zero.
inline int64_t nearest_second(int64_t us) {
    return us >= 0 ? (us + 500000) / 1000000 : -((-us + 500000) / 1000000);
}

// A GNSS reading: the UTC second it gives and the PPS edge (esp_timer us) it labels.
struct Candidate {
    int64_t utc_s;
    int64_t edge_us;
};

// Two readings agree when their UTC seconds advance by the number of seconds
// that passed between their PPS edges.
inline bool candidates_agree(const Candidate &earlier, const Candidate &later) {
    const int64_t edge_gap_us = later.edge_us - earlier.edge_us;
    if (edge_gap_us <= 0) return false;
    return later.utc_s - earlier.utc_s == nearest_second(edge_gap_us);
}

enum class Verdict {
    Accept,  // matches the running clock to within half a second
    Confirm, // differs by whole seconds: wait for the next reading before acting
    Step,    // the same whole-second difference twice in a row, within the threshold: step the clock
    Fail,    // confirmed beyond the threshold, or readings that keep disagreeing: sanity check failed
};

// Decides what to do with a GNSS reading, given its difference from the running
// clock at the same PPS edge. A single reading that is off by whole seconds is
// never acted on: one mislabelled NMEA sentence must not step the clock or
// trigger a reboot.
class StepGuard {
public:
    StepGuard(int64_t threshold_s, int max_mismatches)
        : threshold_s_(threshold_s), max_mismatches_(max_mismatches) {}

    Verdict evaluate(int64_t delta_us) {
        const int64_t delta_s = nearest_second(delta_us);
        if (delta_s == 0) {
            reset();
            return Verdict::Accept;
        }
        ++mismatches_;
        if (delta_s == pending_s_) {
            const bool within = (delta_s >= -threshold_s_) && (delta_s <= threshold_s_);
            reset();
            return within ? Verdict::Step : Verdict::Fail;
        }
        pending_s_ = delta_s;
        if (mismatches_ >= max_mismatches_) {
            reset();
            return Verdict::Fail;
        }
        return Verdict::Confirm;
    }

    // The whole-second difference awaiting confirmation (0 when none).
    int64_t pending_s() const { return pending_s_; }

private:
    void reset() {
        pending_s_ = 0;
        mismatches_ = 0;
    }

    int64_t threshold_s_;
    int max_mismatches_;
    int64_t pending_s_ = 0;
    int mismatches_ = 0;
};

} // namespace TimingRules
