#include "tusb.h"
#include "pico/unique_id.h"
#include <string.h>

#define USB_VID           0x2E8A
#define USB_PID           0x1020
#define USB_BCD           0x0200
#define MS_OS_VENDOR_CODE 0x01

enum {
    ITF_NUM_XINPUT = 0,
    ITF_NUM_CDC,
    ITF_NUM_CDC_DATA,
    ITF_NUM_TOTAL
};

#define EPNUM_XINPUT_OUT   0x01
#define EPNUM_XINPUT_IN    0x81
#define EPNUM_CDC_NOTIF    0x82
#define EPNUM_CDC_OUT      0x03
#define EPNUM_CDC_IN       0x83

static tusb_desc_device_t const desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = USB_BCD,
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = USB_VID,
    .idProduct          = USB_PID,
    .bcdDevice          = 0x0100,
    .iManufacturer      = 0x01,
    .iProduct           = 0x02,
    .iSerialNumber      = 0x03,
    .bNumConfigurations = 0x01
};

uint8_t const * tud_descriptor_device_cb(void) {
    return (uint8_t const *) &desc_device;
}

#define XINPUT_DESC_LEN   40
#define CONFIG_TOTAL_LEN  (TUD_CONFIG_DESC_LEN + XINPUT_DESC_LEN + TUD_CDC_DESC_LEN)

static uint8_t const desc_configuration[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 500),
    9, TUSB_DESC_INTERFACE, ITF_NUM_XINPUT, 0, 2, 0xFF, 0x5D, 0x01, 0,
    0x11, 0x21, 0x00, 0x01, 0x01, 0x25, EPNUM_XINPUT_IN, 0x14,
    0x00, 0x00, 0x00, 0x00, 0x13, EPNUM_XINPUT_OUT, 0x08, 0x00, 0x00,
    7, TUSB_DESC_ENDPOINT, EPNUM_XINPUT_IN, TUSB_XFER_INTERRUPT, U16_TO_U8S_LE(32), 1,
    7, TUSB_DESC_ENDPOINT, EPNUM_XINPUT_OUT, TUSB_XFER_INTERRUPT, U16_TO_U8S_LE(32), 8,
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC, 4, EPNUM_CDC_NOTIF, 8, EPNUM_CDC_OUT, EPNUM_CDC_IN, 64)
};

uint8_t const * tud_descriptor_configuration_cb(uint8_t index) {
    (void) index;
    return desc_configuration;
}

static uint8_t const desc_ms_os_compat_id[] = {
    0x28, 0x00, 0x00, 0x00,
    0x00, 0x01,
    0x04, 0x00,
    0x01,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    ITF_NUM_XINPUT,
    0x01,
    'X', 'U', 'S', 'B', '1', '0', 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static uint8_t const desc_ms_os_str[] = {
    0x12, TUSB_DESC_STRING,
    'M', 0, 'S', 0, 'F', 0, 'T', 0, '1', 0, '0', 0, '0', 0,
    MS_OS_VENDOR_CODE, 0x00
};

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const * request) {
    if (stage != CONTROL_STAGE_SETUP) return true;
    if (request->bmRequestType_bit.type == TUSB_REQ_TYPE_VENDOR &&
        request->bRequest == MS_OS_VENDOR_CODE &&
        request->wIndex == 0x0004) {
        return tud_control_xfer(rhport, request, (void *) desc_ms_os_compat_id, sizeof(desc_ms_os_compat_id));
    }
    return false;
}

static char serial_str[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
static char const * string_desc_arr[] = {
    (const char[]) { 0x09, 0x04 },
    "ZeroX Custom",
    "ZeroX AI 1000Hz XInput Controller",
    serial_str,
    "ZeroX Config Serial"
};
static uint16_t _desc_str[32];

uint16_t const * tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void) langid;
    if (index == 0xEE) return (uint16_t const *) desc_ms_os_str;
    if (index == 3 && serial_str[0] == '\0') pico_get_unique_board_id_string(serial_str, sizeof(serial_str));
    uint8_t chr_count;
    if (index == 0) {
        memcpy(&_desc_str[1], string_desc_arr[0], 2);
        chr_count = 1;
    } else {
        if (index >= sizeof(string_desc_arr) / sizeof(string_desc_arr[0])) return NULL;
        const char * str = string_desc_arr[index];
        chr_count = (uint8_t) strlen(str);
        if (chr_count > 31) chr_count = 31;
        for (uint8_t i = 0; i < chr_count; i++) _desc_str[1 + i] = str[i];
    }
    _desc_str[0] = (uint16_t) ((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));
    return _desc_str;
}
