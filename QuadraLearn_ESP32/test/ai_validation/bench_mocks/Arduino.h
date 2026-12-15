//AI-only UART stand-in. Never included by PlatformIO firmware.
#ifndef AI_ARDUINO_H
#define AI_ARDUINO_H
#include <stdint.h>
#include <stddef.h>
#include <string>
#define SERIAL_8N1 0
struct AiSerial {
    std::string input, output;
    int capacity = 64;
    unsigned long baud = 0;
    uint64_t *clock_us = NULL; //Optional real-rate transmit FIFO simulation.
    uint64_t drained_at_us = 0;
    double queued = 0;
    void drain(void) {
        if (!clock_us) return;
        if (*clock_us>=drained_at_us) queued-=(double)(*clock_us-drained_at_us)*baud/10000000.0;
        if (queued<0) queued=0;
        drained_at_us=*clock_us;
    }
    void begin(unsigned long rate,int=SERIAL_8N1,int=-1,int=-1) { baud = rate; }
    int availableForWrite(void) { drain(); return capacity-(int)(queued+0.999999); }
    int available(void) { return (int)input.size(); }
    int read(void) { if (input.empty()) return -1; int c = (unsigned char)input[0]; input.erase(0,1); return c; }
    size_t write(const uint8_t *p, size_t n) { if(clock_us) queued+=n; output.append((const char *)p,n); return n; }
};
extern AiSerial Serial;
#endif
