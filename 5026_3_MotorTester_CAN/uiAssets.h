#ifndef UI_ASSETS_H
#define UI_ASSETS_H

#include <Arduino.h>
#include <U8g2lib.h>

// Icons
extern const unsigned char battery_icon[];
extern const unsigned char run_up_arrow[];

// Toggle animation frames
extern const int loop_ccw_frames_LEN;
extern const int loop_cw_frames_LEN;
extern const unsigned char* const loop_ccw_frames[];
extern const unsigned char* const loop_cw_frames[];

// Custom font
extern const uint8_t silom_8px[];
extern const uint8_t silom_9px[];
extern const uint8_t silom_11px[];

#endif
