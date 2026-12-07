// The name the DGX sees: /dev/serial/by-id/usb-Teensyduino_UGV-DRIVE_<serial>-if00
//
// Left as the default, the board is "USB Serial" like every other Teensy (the rear camera's is SIYI-SBUS), and
// ugv_drive would have to open serial ports it does not own to find this one.
#include "usb_names.h"

#define PRODUCT_NAME      {'U', 'G', 'V', '-', 'D', 'R', 'I', 'V', 'E'}
#define PRODUCT_NAME_LEN  9

struct usb_string_descriptor_struct usb_string_product_name = {
  2 + PRODUCT_NAME_LEN * 2,
  3,
  PRODUCT_NAME
};
