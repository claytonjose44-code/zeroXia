#include "xinput_driver.h"
#include "tusb.h"
#include "device/usbd_pvt.h"
#include <string.h>

static uint8_t _ep_in  = 0;
static uint8_t _ep_out = 0;
CFG_TUSB_MEM_ALIGN static uint8_t _in_buf[32];
CFG_TUSB_MEM_ALIGN static uint8_t _out_buf[32];
static uint8_t _rumble_big = 0, _rumble_small = 0;

static void xinput_init(void) { _ep_in = 0; _ep_out = 0; }
static void xinput_reset(uint8_t rhport) { (void)rhport; _ep_in = 0; _ep_out = 0; _rumble_big = 0; _rumble_small = 0; }

static uint16_t xinput_open(uint8_t rhport, tusb_desc_interface_t const * itf_desc, uint16_t max_len) {
    (void) max_len;
    TU_VERIFY(itf_desc->bInterfaceClass == 0xFF && itf_desc->bInterfaceSubClass == 0x5D && itf_desc->bInterfaceProtocol == 0x01, 0);
    uint16_t drv_len = sizeof(tusb_desc_interface_t);
    uint8_t const * p_desc = tu_desc_next(itf_desc);
    if (tu_desc_type(p_desc) == 0x21) { drv_len += tu_desc_len(p_desc); p_desc = tu_desc_next(p_desc); }
    for (uint8_t i = 0; i < itf_desc->bNumEndpoints; i++) {
        tusb_desc_endpoint_t const * ep_desc = (tusb_desc_endpoint_t const *) p_desc;
        TU_VERIFY(ep_desc->bDescriptorType == TUSB_DESC_ENDPOINT, 0);
        TU_ASSERT(usbd_edpt_open(rhport, ep_desc), 0);
        if (tu_edpt_dir(ep_desc->bEndpointAddress) == TUSB_DIR_IN) _ep_in = ep_desc->bEndpointAddress;
        else _ep_out = ep_desc->bEndpointAddress;
        drv_len += tu_desc_len(ep_desc);
        p_desc = tu_desc_next(p_desc);
    }
    if (_ep_out && usbd_edpt_claim(rhport, _ep_out)) {
        if (!usbd_edpt_xfer(rhport, _ep_out, _out_buf, sizeof(_out_buf))) usbd_edpt_release(rhport, _ep_out);
    }
    return drv_len;
}

static bool xinput_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const * request) {
    (void)rhport; (void)stage; (void)request; return true;
}

static bool xinput_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t xferred_bytes) {
    if (result == XFER_RESULT_SUCCESS && ep_addr == _ep_out) {
        if (xferred_bytes >= 5 && _out_buf[0] == 0x00 && _out_buf[1] == 0x08) {
            _rumble_big = _out_buf[3]; _rumble_small = _out_buf[4];
        }
        if (usbd_edpt_claim(rhport, _ep_out)) {
            if (!usbd_edpt_xfer(rhport, _ep_out, _out_buf, sizeof(_out_buf))) usbd_edpt_release(rhport, _ep_out);
        }
    }
    return true;
}

static usbd_class_driver_t const _xinput_class_driver = {
    .init = xinput_init, .reset = xinput_reset, .open = xinput_open,
    .control_xfer_cb = xinput_control_xfer_cb, .xfer_cb = xinput_xfer_cb, .sof = NULL
};

usbd_class_driver_t const * usbd_app_driver_get_cb(uint8_t * driver_count) { *driver_count = 1; return &_xinput_class_driver; }
bool xinput_ready(void) { return tud_mounted() && _ep_in != 0 && !usbd_edpt_busy(0, _ep_in); }
bool xinput_send_report(const xinput_report_t * report) {
    if (!xinput_ready() || !usbd_edpt_claim(0, _ep_in)) return false;
    memcpy(_in_buf, report, sizeof(xinput_report_t));
    if (!usbd_edpt_xfer(0, _ep_in, _in_buf, sizeof(xinput_report_t))) { usbd_edpt_release(0, _ep_in); return false; }
    return true;
}
void xinput_get_rumble(uint8_t * big_motor, uint8_t * small_motor) {
    if (big_motor) *big_motor = _rumble_big;
    if (small_motor) *small_motor = _rumble_small;
}
