#include <string.h>

#include "stm32g0xx.h"
#include "tusb.h"

// For development only. Get a VID/PID pair (for example from pid.codes) before
// boards leave the lab, and change fixtureaction/client.py with it.
#define USB_VID 0xCAFE
#define USB_PID 0x4641

uint8_t const* tud_descriptor_device_cb(void) {
  static tusb_desc_device_t const desc = {
      .bLength = sizeof(tusb_desc_device_t),
      .bDescriptorType = TUSB_DESC_DEVICE,
      .bcdUSB = 0x0200,
      .bDeviceClass = TUSB_CLASS_MISC,
      .bDeviceSubClass = MISC_SUBCLASS_COMMON,
      .bDeviceProtocol = MISC_PROTOCOL_IAD,
      .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
      .idVendor = USB_VID,
      .idProduct = USB_PID,
      .bcdDevice = 0x0100,
      .iManufacturer = 1,
      .iProduct = 2,
      .iSerialNumber = 3,
      .bNumConfigurations = 1,
  };
  return (uint8_t const*)&desc;
}

uint8_t const* tud_descriptor_configuration_cb(uint8_t index) {
  (void)index;
  static uint8_t const desc[] = {
      TUD_CONFIG_DESCRIPTOR(1, 2, 0, TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN, 0, 250),
      TUD_CDC_DESCRIPTOR(0, 4, 0x81, 8, 0x02, 0x82, 64),
  };
  return desc;
}

// 24 hex digits and the terminator.
void usb_serial_number(char out[25]) {
  static char const hex[] = "0123456789ABCDEF";
  uint8_t const* uid = (uint8_t const*)UID_BASE;
  for (int i = 0; i < 12; ++i) {
    out[2 * i] = hex[uid[i] >> 4];
    out[2 * i + 1] = hex[uid[i] & 15];
  }
  out[24] = 0;
}

uint16_t const* tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
  (void)langid;
  static uint16_t desc[33];
  char serial[25];
  char const* text;
  switch (index) {
    case 0:
      desc[0] = (TUSB_DESC_STRING << 8) | 4;
      desc[1] = 0x0409;
      return desc;
    case 1: text = "Bitcrush Testing"; break;
    case 2: text = "FixtureAction"; break;
    case 3:
      usb_serial_number(serial);
      text = serial;
      break;
    case 4: text = "JSON-RPC"; break;
    default: return NULL;
  }
  size_t const n = strlen(text);
  for (size_t i = 0; i < n; ++i) desc[1 + i] = (uint16_t)text[i];
  desc[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * n + 2));
  return desc;
}
