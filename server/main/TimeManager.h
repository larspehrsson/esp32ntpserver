#pragma once

#include <cstdint>
#include <ctime>

namespace TimeManager {

void setup_pps();
void clear_pps_events();
void pps_discipline_task(void *parameter);
uint64_t get_current_time_in_ntp64_format();

// Utilities
time_t epoch_from_utc(int year, int month, int day, int hour, int minute, int second);

} // namespace TimeManager
