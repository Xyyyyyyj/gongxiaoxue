#pragma once

class LcdDisplay;

/** NMEA GPS @ 9600 baud on GPS_UART_RX_PIN; UI strip after display SetupUI(). */
void CompactWifiLcdGpsStart(LcdDisplay* display);
