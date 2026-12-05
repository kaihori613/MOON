#pragma once
// Host stub of avr-libc's watchdog API: same names, no behaviour.
#define WDTO_15MS  0
#define WDTO_30MS  1
#define WDTO_60MS  2
#define WDTO_120MS 3
#define WDTO_250MS 4
#define WDTO_500MS 5
#define WDTO_1S    6
#define WDTO_2S    7
#define WDTO_4S    8
#define WDTO_8S    9
inline void wdt_enable(unsigned char) {}
inline void wdt_disable() {}
inline void wdt_reset() {}
