#ifndef _XINPUT_DRIVER_H_
#define _XINPUT_DRIVER_H_

#include <stdint.h>
#include <stdbool.h>

#define XINPUT_BTN_UP      (1 << 0)
#define XINPUT_BTN_DOWN    (1 << 1)
#define XINPUT_BTN_LEFT    (1 << 2)
#define XINPUT_BTN_RIGHT   (1 << 3)
#define XINPUT_BTN_START   (1 << 4)
#define XINPUT_BTN_BACK    (1 << 5)
#define XINPUT_BTN_L3      (1 << 6)
#define XINPUT_BTN_R3      (1 << 7)

#define XINPUT_BTN_LB      (1 << 0)
#define XINPUT_BTN_RB      (1 << 1)
#define XINPUT_BTN_GUIDE   (1 << 2)
#define XINPUT_BTN_A       (1 << 4)
#define XINPUT_BTN_B       (1 << 5)
#define XINPUT_BTN_X       (1 << 6)
#define XINPUT_BTN_Y       (1 << 7)

typedef struct __attribute__((packed)) {
    uint8_t  report_id;
    uint8_t  report_size;
    uint8_t  buttons1;
    uint8_t  buttons2;
    uint8_t  lt;
    uint8_t  rt;
    int16_t  lx;
    int16_t  ly;
    int16_t  rx;
    int16_t  ry;
    uint8_t  reserved[6];
} xinput_report_t;

bool xinput_ready(void);
bool xinput_send_report(const xinput_report_t * report);
void xinput_get_rumble(uint8_t * big_motor, uint8_t * small_motor);

#endif
