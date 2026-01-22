SBUS to CRSF convertion firmware for EPS32
------------------------------------------

Runs on ESP32C3 Mini dev board out of the box, for other dev boards you might need to change PIN numbers, which is trivial.
It uses timer to send CRSF data which might not be needed, in this case just comment that condition.
By default speed is 921600 (default speed which handsets use), could be changed for any other.

This converter could be also used to directly feed ExpressLRS transmitter module.
