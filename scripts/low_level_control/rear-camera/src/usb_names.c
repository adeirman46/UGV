// The name the DGX sees: /dev/serial/by-id/usb-Teensyduino_SIYI-SBUS_<serial>-if00
//
// Left as the default, the board is "USB Serial" like every other Teensy, and
// the host would have to open serial ports it does not own (the V6X, another
// Teensy) to find this one.
#include "usb_names.h"

#define PRODUCT_NAME      {'S', 'I', 'Y', 'I', '-', 'S', 'B', 'U', 'S'}
#define PRODUCT_NAME_LEN  9

struct usb_string_descriptor_struct usb_string_product_name = {
  2 + PRODUCT_NAME_LEN * 2,
  3,
  PRODUCT_NAME
};
