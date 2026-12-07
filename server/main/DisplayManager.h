#pragma once

#include <ctime>
#include <cstdint>

namespace DisplayManager {

void setup();
void display_line(uint8_t row, const char *text);
void update_task(void *parameter);
void setup_up_time_button();
bool check_uptime_request();

// Utilities
void format_local_date_time(time_t utc_time, char *date_string, size_t date_size, char *time_string, size_t time_size);
void get_uptime(char *buffer, size_t buffer_size);

} // namespace DisplayManager
