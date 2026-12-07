#pragma once

#include <cstdint>
#include <ctime>

namespace TimeManager {

void setup_pps();
void clear_pps_events();
void pps_discipline_task(void *parameter);
uint64_t get_current_time_in_ntp64_format();
// UTC (epoch us) that the disciplined clock gives for an esp_timer time.
// Only meaningful once SystemState::ref_valid is set.
int64_t wall_us_at(int64_t mono_us);

// Utilities
time_t epoch_from_utc(int year, int month, int day, int hour, int minute, int second);

} // namespace TimeManager
