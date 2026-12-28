// USB host for the gamepad receiver: hot-plug, read the interrupt IN endpoint, keep the last report.
#include "gamepad.h"
#include <string.h>
#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "usb/usb_helpers.h"
#include "usb/usb_host.h"

static const char *TAG = "gamepad";

#define VID 0x0079
#define PID 0x181C
#define REPORT_LEN 9
#define STALE_US 200000      // no report this long: not present (unplugged)

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static gamepad_t s_pad;
static int64_t s_last_us;

static usb_host_client_handle_t s_client;
static usb_device_handle_t s_dev;
static int s_iface = -1;
static usb_transfer_t *s_in;
static volatile int s_new_addr = -1;
static volatile bool s_gone;

static float axis(uint8_t b) { return b >= 128 ? (b - 128) / 127.0f : (b - 128) / 128.0f; }

void gamepad_parse(const uint8_t *r, gamepad_t *g) {
    g->buttons = (uint16_t)(r[0] | (r[1] << 8)) & 0x7FFF;
    int hat = r[2] & 0x0F;
    g->hat = hat <= 7 ? hat : -1;
    g->lx = axis(r[3]);
    g->ly = -axis(r[4]);           // report: up = 0
    g->rx = axis(r[5]);
    g->ry = -axis(r[6]);
    g->r2 = r[7] / 255.0f;
    g->l2 = r[8] / 255.0f;
}

gamepad_t gamepad_get(void) {
    taskENTER_CRITICAL(&s_lock);
    gamepad_t g = s_pad;
    bool fresh = s_last_us && esp_timer_get_time() - s_last_us < STALE_US;
    taskEXIT_CRITICAL(&s_lock);
    if (!fresh) {
        uint32_t n = g.reports;
        memset(&g, 0, sizeof g);
        g.hat = -1;
        g.reports = n;
    }
    g.present = fresh;
    return g;
}

static void client_cb(const usb_host_client_event_msg_t *msg, void *arg) {
    if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) s_new_addr = msg->new_dev.address;
    else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) s_gone = true;
}

static void in_cb(usb_transfer_t *t) {
    if (t->status == USB_TRANSFER_STATUS_COMPLETED && t->actual_num_bytes == REPORT_LEN) {
        gamepad_t g;
        gamepad_parse(t->data_buffer, &g);
        taskENTER_CRITICAL(&s_lock);
        g.reports = s_pad.reports + 1;
        g.present = true;
        s_pad = g;
        s_last_us = esp_timer_get_time();
        taskEXIT_CRITICAL(&s_lock);
    }
    if (t->status == USB_TRANSFER_STATUS_NO_DEVICE || t->status == USB_TRANSFER_STATUS_CANCELED || s_gone) return;
    if (usb_host_transfer_submit(t) != ESP_OK) ESP_LOGW(TAG, "resubmit failed");
}

static void close_device(void) {
    if (!s_dev) return;
    if (s_iface >= 0) usb_host_interface_release(s_client, s_dev, s_iface);
    s_iface = -1;
    usb_host_device_close(s_client, s_dev);
    s_dev = NULL;
}

static void open_device(int addr) {
    if (usb_host_device_open(s_client, addr, &s_dev) != ESP_OK) { s_dev = NULL; return; }
    const usb_device_desc_t *dd;
    usb_host_get_device_descriptor(s_dev, &dd);
    if (dd->idVendor != VID || dd->idProduct != PID) {
        ESP_LOGW(TAG, "USB device %04x:%04x is not the gamepad receiver: ignored", dd->idVendor, dd->idProduct);
        close_device();
        return;
    }
    // Interface 0, endpoint 0x81 (interrupt IN, 64 bytes), as the receiver reports them.
    const usb_config_desc_t *cd;
    usb_host_get_active_config_descriptor(s_dev, &cd);
    int offset = 0, ep = -1, mps = 0, iface = -1;
    const usb_standard_desc_t *d = (const usb_standard_desc_t *)cd;
    while (ep < 0 && (d = usb_parse_next_descriptor(d, cd->wTotalLength, &offset)) != NULL) {
        if (d->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE) {
            iface = ((const usb_intf_desc_t *)d)->bInterfaceNumber;
        } else if (d->bDescriptorType == USB_B_DESCRIPTOR_TYPE_ENDPOINT) {
            const usb_ep_desc_t *e = (const usb_ep_desc_t *)d;
            if ((e->bEndpointAddress & 0x80) && (e->bmAttributes & 3) == 3) { ep = e->bEndpointAddress; mps = e->wMaxPacketSize; }
        }
    }
    if (ep < 0 || mps > 64 || usb_host_interface_claim(s_client, s_dev, iface, 0) != ESP_OK) {
        ESP_LOGW(TAG, "gamepad receiver: no usable endpoint");
        close_device();
        return;
    }
    s_iface = iface;
    s_gone = false;
    s_in->num_bytes = mps;
    s_in->device_handle = s_dev;
    s_in->bEndpointAddress = ep;
    s_in->callback = in_cb;
    s_in->timeout_ms = 0;
    if (usb_host_transfer_submit(s_in) != ESP_OK) { close_device(); return; }
    ESP_LOGI(TAG, "gamepad receiver connected");
}

static void lib_task(void *arg) {
    for (;;) {
        uint32_t flags;
        usb_host_lib_handle_events(portMAX_DELAY, &flags);
    }
}

static void client_task(void *arg) {
    for (;;) {
        usb_host_client_handle_events(s_client, pdMS_TO_TICKS(50));
        if (s_gone && s_dev) {
            ESP_LOGI(TAG, "gamepad receiver unplugged");
            close_device();
        }
        if (s_new_addr >= 0) {
            int a = s_new_addr;
            s_new_addr = -1;
            if (!s_dev) open_device(a);
        }
    }
}

void gamepad_start(void) {
    s_pad.hat = -1;
    usb_host_config_t hc = {.skip_phy_setup = false, .intr_flags = ESP_INTR_FLAG_LEVEL1};
    if (usb_host_install(&hc) != ESP_OK) { ESP_LOGE(TAG, "USB host install failed: no gamepad"); return; }
    usb_host_client_config_t cc = {.is_synchronous = false, .max_num_event_msg = 5,
                                   .async = {.client_event_callback = client_cb, .callback_arg = NULL}};
    if (usb_host_client_register(&cc, &s_client) != ESP_OK ||
        usb_host_transfer_alloc(64, 0, &s_in) != ESP_OK) {
        ESP_LOGE(TAG, "USB client setup failed: no gamepad");
        return;
    }
    xTaskCreatePinnedToCore(lib_task, "usb_lib", 3072, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(client_task, "usb_pad", 4096, NULL, 4, NULL, 1);
}
