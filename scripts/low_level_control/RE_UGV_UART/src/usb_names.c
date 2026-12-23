// The rear Teensy's USB name: /dev/serial/by-id/usb-Teensyduino_UGV-RF-REAR_<serial>-if00, so it is never taken for
// the drive Teensy (UGV-DRIVE) while it is on USB to be flashed or watched.
#include "usb_names.h"

#define PRODUCT_NAME      {'U', 'G', 'V', '-', 'R', 'F', '-', 'R', 'E', 'A', 'R'}
#define PRODUCT_NAME_LEN  11

struct usb_string_descriptor_struct usb_string_product_name = {
  2 + PRODUCT_NAME_LEN * 2,
  3,
  PRODUCT_NAME
};
