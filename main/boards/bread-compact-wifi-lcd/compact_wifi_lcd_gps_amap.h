#pragma once

/** If AMAP_WEB_API_KEY set, may start HTTP regeo + one UI alert after first fix (per boot). Safe from any task. */
void CompactWifiLcdGpsMaybeAmapFromNmea(const char* lat_nmea, char ns, const char* lon_nmea, char ew);
