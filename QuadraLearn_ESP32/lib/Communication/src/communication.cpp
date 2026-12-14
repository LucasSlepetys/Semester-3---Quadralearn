/*
 * Small UART line pump. The CPU returns between limited chunks of serial work.
 * A full TX slot makes the caller defer a reply or skip old telemetry.
 * RX overflows discard that whole line; a partial line is never a command.
 * Parsing and command behaviour belong to the selected application.
 */
#include "communication.h"
#include <Arduino.h>
#include <string.h>

static char rx[COMMUNICATION_RX_CAPACITY];
static char tx[COMMUNICATION_TX_CAPACITY];
static size_t rx_count, tx_count, tx_sent;
static int rx_ready, rx_overflow;

void communication_initialize(uint32_t baud)
{
    rx_count = tx_count = tx_sent = 0;
    rx_ready = rx_overflow = 0;
    Serial.begin(baud, SERIAL_8N1, 21, 43); // changed "from Serial.begin(baud);" to fit the RPi-ESP32 UART wiring
}

void communication_update(void)
{
    int space = Serial.availableForWrite();
    size_t count = tx_count - tx_sent;
    if (count > 128)
        count = 128;
    if (space < 0)
        space = 0;
    if (count > (size_t)space)
        count = (size_t)space;
    if (count)
        tx_sent += Serial.write((const uint8_t *)tx + tx_sent, count);
    if (tx_sent == tx_count)
        tx_sent = tx_count = 0;

    for (int i = 0; i < 128 && !rx_ready && Serial.available() > 0; i++)
    {
        int c = Serial.read();
        if (c < 0)
            break;
        if (c == '\n')
        {
            rx[rx_count] = '\0';
            if (rx_count || rx_overflow)
                rx_ready = 1;
        }
        else if (c != '\r' && !rx_overflow)
        {
            if (rx_count + 1 < sizeof(rx))
                rx[rx_count++] = (char)c;
            else
                rx_overflow = 1;
        }
    }
}

int communication_get_line(char *out, size_t capacity)
{
    if (!rx_ready)
        return 0;
    int result = rx_overflow || out == NULL || capacity <= rx_count ? -1 : 1;
    if (result == 1)
        memcpy(out, rx, rx_count + 1);
    rx_count = 0;
    rx_ready = rx_overflow = 0;
    return result;
}

int communication_queue_line(const char *line)
{
    if (tx_count || line == NULL)
        return 0;
    size_t size = strlen(line);
    if (size + 1 > sizeof(tx))
        return 0;
    memcpy(tx, line, size);
    tx[size] = '\n';
    tx_count = size + 1;
    tx_sent = 0;
    return 1;
}

int communication_can_send(void) { return tx_count == 0; }
