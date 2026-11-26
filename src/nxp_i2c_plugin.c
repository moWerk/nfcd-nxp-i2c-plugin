/*
 * nfcd plugin: NCI over I2C for NXP NFC controllers (PN553/PN557 class) on a
 * mainline kernel, without the Android HAL and without a kernel NFC driver.
 *
 * libncicore runs the NCI protocol in user space and needs only an I/O
 * backend (NciHalIo). This plugin provides it with i2c-dev for the frames and
 * the GPIO character device (uAPI v2) for the enable line (VEN), the
 * interrupt line (IRQ, the controller has a frame to read) and the firmware
 * download line (kept low). The kernel must not bind a driver to the
 * controller's address (no nxp-nci node in the device tree).
 *
 * Configuration: /etc/nfcd/nxp-i2c.conf, group [nxp-i2c]:
 *   i2c=/dev/nfc-i2c  address=0x28  gpiochip=/dev/nfc-gpiochip
 *   ven=69  irq=70  firmware=31
 * The defaults are the F(x)tec Pro1-X (SM6115, PN557 on QUP i2c@4a84000).
 *
 * Copyright (C) 2026 moWerk. BSD license, as nfcd and its plugins.
 */

#define GLOG_MODULE_NAME nxp_i2c_log

#include <nci_adapter_impl.h>
#include <nci_core.h>
#include <nci_hal.h>

#include <nfc_adapter.h>
#include <nfc_manager.h>
#include <nfc_plugin_impl.h>

#include <gutil_log.h>
#include <gutil_misc.h>
#include <gutil_macros.h>

/* GPIO uAPI v2 from Linux 7.3 (src/uapi): SailfishOS ships 4.4 kernel headers */
#include <linux/gpio.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <unistd.h>

GLOG_MODULE_DEFINE("nxp-i2c");

#define NXP_I2C_CONFIG_FILE "/etc/nfcd/nxp-i2c.conf"
#define NXP_I2C_CONFIG_GROUP "nxp-i2c"
#define NXP_I2C_INIT_FILE "/etc/nfcd/nxp-i2c-init.hex"
#define INIT_RSP_TIMEOUT_US 500000

#define NCI_HEADER_SIZE 3
#define NCI_MAX_PAYLOAD 255
#define WRITE_RETRIES 5
#define WRITE_RETRY_US 2000
#define VEN_OFF_US 10000
#define VEN_ON_US 20000

typedef struct nxp_i2c_config {
    char* i2c;
    int address;
    char* gpiochip;
    int ven;
    int irq;
    int firmware;
    char* init;
} NxpI2cConfig;

/*==========================================================================*
 * Adapter
 *==========================================================================*/

typedef NciAdapterClass NxpI2cAdapterClass;
typedef struct nxp_i2c_adapter {
    NciAdapter adapter;
    NciHalIo hal_io;
    NciHalClient* hal_client;
    NxpI2cConfig config;
    int i2c_fd;
    int ven_fd;
    int fw_fd;
    int irq_fd;
    guint irq_watch;
    guint write_idle;
    NciHalClientFunc write_complete;
    gboolean write_ok;
    gboolean power_on;
    gboolean need_power;
    guint8 nci_version;
} NxpI2cAdapter;

#define PARENT_CLASS nxp_i2c_adapter_parent_class
#define PARENT_TYPE NCI_TYPE_ADAPTER
#define THIS_TYPE nxp_i2c_adapter_get_type()
#define THIS(obj) G_TYPE_CHECK_INSTANCE_CAST(obj, THIS_TYPE, NxpI2cAdapter)

GType THIS_TYPE G_GNUC_INTERNAL;
G_DEFINE_TYPE(NxpI2cAdapter, nxp_i2c_adapter, PARENT_TYPE)

static
int
nxp_i2c_request_line(
    int chip,
    int offset,
    gboolean output,
    int value,
    gboolean rising_edge)
{
    struct gpio_v2_line_request req;

    memset(&req, 0, sizeof(req));
    req.offsets[0] = offset;
    req.num_lines = 1;
    g_strlcpy(req.consumer, "nfcd-nxp-i2c", sizeof(req.consumer));
    if (output) {
        req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
        req.config.num_attrs = 1;
        req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
        req.config.attrs[0].attr.values = value ? 1 : 0;
        req.config.attrs[0].mask = 1;
    } else {
        req.config.flags = GPIO_V2_LINE_FLAG_INPUT;
        if (rising_edge) {
            req.config.flags |= GPIO_V2_LINE_FLAG_EDGE_RISING;
        }
    }
    if (ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &req) < 0) {
        GERR("gpio line %d: %s", offset, strerror(errno));
        return -1;
    }
    return req.fd;
}

static
void
nxp_i2c_set_line(
    int fd,
    int value)
{
    struct gpio_v2_line_values v = { .bits = value ? 1 : 0, .mask = 1 };

    if (ioctl(fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &v) < 0) {
        GWARN("gpio set: %s", strerror(errno));
    }
}

static
int
nxp_i2c_get_line(
    int fd)
{
    struct gpio_v2_line_values v = { .bits = 0, .mask = 1 };

    if (ioctl(fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &v) < 0) {
        return 0;
    }
    return (v.bits & 1) ? 1 : 0;
}

/* Read every frame the controller has: IRQ stays high while one is pending. */
static
void
nxp_i2c_adapter_read_frames(
    NxpI2cAdapter* self)
{
    int frames = 0;

    while (self->i2c_fd >= 0 && nxp_i2c_get_line(self->irq_fd) && frames < 16) {
        guint8 buf[NCI_HEADER_SIZE + NCI_MAX_PAYLOAD];
        ssize_t n = read(self->i2c_fd, buf, NCI_HEADER_SIZE);
        guint len;

        if (n != NCI_HEADER_SIZE) {
            GWARN("header read: %s", n < 0 ? strerror(errno) : "short");
            break;
        }
        len = buf[2];
        if (len && read(self->i2c_fd, buf + NCI_HEADER_SIZE, len) != (ssize_t)len) {
            GWARN("payload read (%u bytes): %s", len, strerror(errno));
            break;
        }
        GDEBUG("< %02x %02x %02x (+%u)", buf[0], buf[1], buf[2], len);
        /* CORE_RESET_NTF (NCI 2.0) carries the NCI version at payload[2] */
        if (buf[0] == 0x60 && buf[1] == 0x00 && len >= 3) {
            self->nci_version = buf[NCI_HEADER_SIZE + 2];
        }
        frames++;
        if (self->hal_client) {
            self->hal_client->fn->read(self->hal_client, buf,
                NCI_HEADER_SIZE + len);
        }
    }
}

static
gboolean
nxp_i2c_adapter_irq_event(
    GIOChannel* source,
    GIOCondition cond,
    gpointer user_data)
{
    NxpI2cAdapter* self = THIS(user_data);
    struct gpio_v2_line_event ev[8];

    if (cond & (G_IO_ERR | G_IO_HUP | G_IO_NVAL)) {
        GERR("irq line error");
        self->irq_watch = 0;
        if (self->hal_client) {
            self->hal_client->fn->error(self->hal_client);
        }
        return G_SOURCE_REMOVE;
    }
    /* Drain the edge events, then read while IRQ is high */
    if (read(self->irq_fd, ev, sizeof(ev)) < 0 && errno != EAGAIN) {
        GWARN("irq event read: %s", strerror(errno));
    }
    nxp_i2c_adapter_read_frames(self);
    return G_SOURCE_CONTINUE;
}

/*
 * One command, waiting for its response (notifications in between are dropped).
 * Returns the response status byte, or -1.
 */
static
int
nxp_i2c_adapter_exchange(
    NxpI2cAdapter* self,
    const guint8* cmd,
    gsize len)
{
    gint64 deadline;
    int i;

    for (i = 0; i < WRITE_RETRIES; i++) {
        if (write(self->i2c_fd, cmd, len) == (ssize_t)len) {
            break;
        }
        g_usleep(WRITE_RETRY_US);
    }
    if (i == WRITE_RETRIES) {
        GWARN("init: write of %02x %02x failed: %s", cmd[0], cmd[1],
            strerror(errno));
        return -1;
    }
    deadline = g_get_monotonic_time() + INIT_RSP_TIMEOUT_US;
    while (g_get_monotonic_time() < deadline) {
        guint8 buf[NCI_HEADER_SIZE + NCI_MAX_PAYLOAD];

        if (!nxp_i2c_get_line(self->irq_fd)) {
            g_usleep(1000);
            continue;
        }
        if (read(self->i2c_fd, buf, NCI_HEADER_SIZE) != NCI_HEADER_SIZE ||
            (buf[2] && read(self->i2c_fd, buf + NCI_HEADER_SIZE, buf[2]) !=
            buf[2])) {
            g_usleep(1000);
            continue;
        }
        if ((buf[0] & 0xe0) == 0x40 && (buf[0] & 0x0f) == (cmd[0] & 0x0f) &&
            buf[1] == cmd[1]) {
            return buf[2] ? buf[NCI_HEADER_SIZE] : 0;
        }
        /* a notification (e.g. CORE_RESET_NTF): not ours to deliver yet */
    }
    GWARN("init: no response to %02x %02x", cmd[0], cmd[1]);
    return -1;
}

/*
 * The controller keeps none of its RF tuning across a power cycle: the Android HAL sends it
 * at every start (clock, TVDD, RF registers A0 0D/A0 0B/..., NCI parameters). Replay that
 * list, captured from the stock HAL, after CORE_RESET (keep configuration) and CORE_INIT;
 * libncicore then resets and initialises again, as Android's stack does.
 */
static
void
nxp_i2c_adapter_vendor_init(
    NxpI2cAdapter* self)
{
    static const guint8 reset[] = { 0x20, 0x00, 0x01, 0x00 };
    static const guint8 init[] = { 0x20, 0x01, 0x02, 0x00, 0x00 };
    char* text = NULL;
    char** lines;
    guint i, sent = 0, failed = 0;

    if (!self->config.init || !self->config.init[0] ||
        !g_file_get_contents(self->config.init, &text, NULL, NULL)) {
        GDEBUG("No vendor init list");
        return;
    }
    if (nxp_i2c_adapter_exchange(self, reset, sizeof(reset)) != 0 ||
        nxp_i2c_adapter_exchange(self, init, sizeof(init)) != 0) {
        GWARN("init: CORE_RESET/CORE_INIT failed, skipping the vendor list");
        g_free(text);
        return;
    }
    lines = g_strsplit(text, "\n", -1);
    for (i = 0; lines[i]; i++) {
        char* l = g_strstrip(lines[i]);
        gsize n = strlen(l) / 2, k;
        guint8* cmd;

        if (!l[0] || l[0] == '#' || (strlen(l) & 1) || n < 3) {
            continue;
        }
        cmd = g_malloc(n);
        for (k = 0; k < n; k++) {
            char hex[3] = { l[2 * k], l[2 * k + 1], 0 };
            cmd[k] = (guint8) g_ascii_strtoull(hex, NULL, 16);
        }
        if (cmd[2] != n - NCI_HEADER_SIZE) {
            GWARN("init: line %u: length byte %u, %u bytes", i + 1, cmd[2],
                (guint)(n - NCI_HEADER_SIZE));
        } else {
            int st = nxp_i2c_adapter_exchange(self, cmd, n);

            sent++;
            if (st != 0) {
                failed++;
                GWARN("init: %02x %02x %02x... status %d", cmd[0], cmd[1],
                    cmd[3], st);
            }
        }
        g_free(cmd);
    }
    g_strfreev(lines);
    g_free(text);
    GINFO("vendor init: %u commands, %u failed", sent, failed);
}

static
void
nxp_i2c_adapter_close_io(
    NxpI2cAdapter* self)
{
    if (self->irq_watch) {
        g_source_remove(self->irq_watch);
        self->irq_watch = 0;
    }
    if (self->write_idle) {
        g_source_remove(self->write_idle);
        self->write_idle = 0;
    }
    if (self->ven_fd >= 0) {
        nxp_i2c_set_line(self->ven_fd, 0);
    }
#define CLOSE_FD(fd) if ((fd) >= 0) { close(fd); (fd) = -1; }
    CLOSE_FD(self->irq_fd);
    CLOSE_FD(self->fw_fd);
    CLOSE_FD(self->ven_fd);
    CLOSE_FD(self->i2c_fd);
#undef CLOSE_FD
}

static
gboolean
nxp_i2c_adapter_open_io(
    NxpI2cAdapter* self)
{
    const NxpI2cConfig* c = &self->config;
    int chip = open(c->gpiochip, O_RDWR | O_CLOEXEC);
    GIOChannel* ch;

    if (chip < 0) {
        GERR("%s: %s", c->gpiochip, strerror(errno));
        return FALSE;
    }
    self->fw_fd = nxp_i2c_request_line(chip, c->firmware, TRUE, 0, FALSE);
    self->ven_fd = nxp_i2c_request_line(chip, c->ven, TRUE, 0, FALSE);
    self->irq_fd = nxp_i2c_request_line(chip, c->irq, FALSE, 0, TRUE);
    close(chip);
    self->i2c_fd = open(c->i2c, O_RDWR | O_CLOEXEC);
    if (self->i2c_fd >= 0 && ioctl(self->i2c_fd, I2C_SLAVE, c->address) < 0) {
        GERR("i2c address 0x%02x: %s", c->address, strerror(errno));
        close(self->i2c_fd);
        self->i2c_fd = -1;
    }
    if (self->fw_fd < 0 || self->ven_fd < 0 || self->irq_fd < 0 ||
        self->i2c_fd < 0) {
        nxp_i2c_adapter_close_io(self);
        return FALSE;
    }
    fcntl(self->irq_fd, F_SETFL, fcntl(self->irq_fd, F_GETFL) | O_NONBLOCK);

    /* Reset by VEN: off, on, let the controller boot */
    nxp_i2c_set_line(self->ven_fd, 0);
    g_usleep(VEN_OFF_US);
    nxp_i2c_set_line(self->ven_fd, 1);
    g_usleep(VEN_ON_US);

    nxp_i2c_adapter_vendor_init(self);

    ch = g_io_channel_unix_new(self->irq_fd);
    self->irq_watch = g_io_add_watch(ch, G_IO_IN | G_IO_PRI | G_IO_ERR |
        G_IO_HUP | G_IO_NVAL, nxp_i2c_adapter_irq_event, self);
    g_io_channel_unref(ch);
    GINFO("%s 0x%02x, %s ven %d irq %d: powered", c->i2c, c->address,
        c->gpiochip, c->ven, c->irq);
    return TRUE;
}

static
void
nxp_i2c_adapter_set_power(
    NxpI2cAdapter* self,
    gboolean on)
{
    NfcAdapter* adapter = NFC_ADAPTER(self);
    NciCore* nci = self->adapter.nci;

    if (on && !self->power_on) {
        if (nxp_i2c_adapter_open_io(self)) {
            self->power_on = TRUE;
            nci_core_restart(nci);
        }
    } else if (!on && self->power_on) {
        nxp_i2c_adapter_close_io(self);
        self->power_on = FALSE;
    }
    nfc_adapter_power_notify(adapter, self->power_on, TRUE);
}

static
void
nxp_i2c_adapter_power_check(
    NxpI2cAdapter* self)
{
    NciCore* nci = self->adapter.nci;

    if (self->power_on && !self->need_power &&
        nci->current_state <= NCI_RFST_IDLE &&
        nci->next_state <= NCI_RFST_IDLE) {
        GDEBUG("Power off");
        nxp_i2c_adapter_set_power(self, FALSE);
    }
}

static
void
nxp_i2c_adapter_current_state_changed(
    NciAdapter* adapter)
{
    NCI_ADAPTER_CLASS(PARENT_CLASS)->current_state_changed(adapter);
    nxp_i2c_adapter_power_check(THIS(adapter));
}

static
void
nxp_i2c_adapter_next_state_changed(
    NciAdapter* adapter)
{
    NCI_ADAPTER_CLASS(PARENT_CLASS)->next_state_changed(adapter);
    nxp_i2c_adapter_power_check(THIS(adapter));
}

static
gboolean
nxp_i2c_adapter_submit_power_request(
    NfcAdapter* adapter,
    gboolean on)
{
    NxpI2cAdapter* self = THIS(adapter);
    NciCore* nci = self->adapter.nci;

    self->need_power = on;
    if (on) {
        if (self->power_on) {
            nci_core_set_state(nci, NCI_RFST_IDLE);
            nfc_adapter_power_notify(adapter, TRUE, TRUE);
        } else {
            nxp_i2c_adapter_set_power(self, TRUE);
        }
        return TRUE;
    }
    if (self->power_on) {
        if (nci->current_state <= NCI_RFST_IDLE) {
            nxp_i2c_adapter_set_power(self, FALSE);
        } else {
            /* Leave RF first; power_check switches off when idle */
            nci_core_set_state(nci, NCI_RFST_IDLE);
        }
        return TRUE;
    }
    nfc_adapter_power_notify(adapter, FALSE, TRUE);
    return TRUE;
}

static
void
nxp_i2c_adapter_cancel_power_request(
    NfcAdapter* adapter)
{
    NxpI2cAdapter* self = THIS(adapter);

    self->need_power = self->power_on;
}

/*==========================================================================*
 * NciHalIo
 *==========================================================================*/

static
NxpI2cAdapter*
nxp_i2c_adapter_from_hal_io(
    NciHalIo* io)
{
    return G_CAST(io, NxpI2cAdapter, hal_io);
}

static
gboolean
nxp_i2c_hal_io_start(
    NciHalIo* io,
    NciHalClient* client)
{
    nxp_i2c_adapter_from_hal_io(io)->hal_client = client;
    return TRUE;
}

static
void
nxp_i2c_hal_io_cancel_write(
    NciHalIo* io)
{
    NxpI2cAdapter* self = nxp_i2c_adapter_from_hal_io(io);

    if (self->write_idle) {
        g_source_remove(self->write_idle);
        self->write_idle = 0;
    }
    self->write_complete = NULL;
}

static
void
nxp_i2c_hal_io_stop(
    NciHalIo* io)
{
    NxpI2cAdapter* self = nxp_i2c_adapter_from_hal_io(io);

    nxp_i2c_hal_io_cancel_write(io);
    self->hal_client = NULL;
}

static
gboolean
nxp_i2c_hal_io_write_done(
    gpointer user_data)
{
    NxpI2cAdapter* self = THIS(user_data);
    NciHalClientFunc complete = self->write_complete;

    self->write_idle = 0;
    self->write_complete = NULL;
    if (complete && self->hal_client) {
        complete(self->hal_client, self->write_ok);
    }
    /* A response may already be waiting */
    nxp_i2c_adapter_read_frames(self);
    return G_SOURCE_REMOVE;
}

/*
 * libncicore asks for "ActivePollF"/"ActiveListenF" as modes 0x05/0x85. NCI 2.0
 * merged the active modes into 0x03/0x83 and made 0x05/0x85 RFU; a PN557 then
 * rejects the whole RF_DISCOVER_CMD (status 1). Drop those entries for NCI 2.0
 * controllers (the A/F active modes 0x03/0x83 stay).
 */
static
void
nxp_i2c_filter_discover(
    NxpI2cAdapter* self,
    GByteArray* buf)
{
    guint8* d = buf->data;
    guint n, i, out;

    if (self->nci_version < 0x20 || buf->len < 4 || d[0] != 0x21 ||
        d[1] != 0x03 || buf->len != (guint)(NCI_HEADER_SIZE + d[2])) {
        return;
    }
    n = d[3];
    if (buf->len != NCI_HEADER_SIZE + 1 + 2 * n) {
        return;
    }
    for (i = 0, out = 0; i < n; i++) {
        guint8 mode = d[4 + 2 * i], freq = d[5 + 2 * i];

        if (mode == 0x05 || mode == 0x85) {
            GDEBUG("RF_DISCOVER: dropping RFU mode 0x%02x (NCI 2.0)", mode);
            continue;
        }
        d[4 + 2 * out] = mode;
        d[5 + 2 * out] = freq;
        out++;
    }
    if (out != n) {
        d[3] = out;
        d[2] = 1 + 2 * out;
        g_byte_array_set_size(buf, NCI_HEADER_SIZE + d[2]);
    }
}

static
gboolean
nxp_i2c_hal_io_write(
    NciHalIo* io,
    const GUtilData* chunks,
    guint count,
    NciHalClientFunc complete)
{
    NxpI2cAdapter* self = nxp_i2c_adapter_from_hal_io(io);
    GByteArray* buf = g_byte_array_new();
    ssize_t n = -1;
    guint i;

    if (self->i2c_fd < 0) {
        g_byte_array_free(buf, TRUE);
        return FALSE;
    }
    for (i = 0; i < count; i++) {
        g_byte_array_append(buf, chunks[i].bytes, chunks[i].size);
    }
    nxp_i2c_filter_discover(self, buf);
    GDEBUG("> %02x %02x %02x (+%u)", buf->data[0], buf->len > 1 ?
        buf->data[1] : 0, buf->len > 2 ? buf->data[2] : 0,
        buf->len > 3 ? buf->len - 3 : 0);
    /* The controller NACKs the first byte while it wakes from standby */
    for (i = 0; i < WRITE_RETRIES; i++) {
        n = write(self->i2c_fd, buf->data, buf->len);
        if (n == (ssize_t)buf->len) {
            break;
        }
        g_usleep(WRITE_RETRY_US);
    }
    self->write_ok = (n == (ssize_t)buf->len);
    if (!self->write_ok) {
        GWARN("i2c write of %u bytes failed: %s", buf->len, strerror(errno));
    }
    g_byte_array_free(buf, TRUE);
    self->write_complete = complete;
    self->write_idle = g_idle_add(nxp_i2c_hal_io_write_done, self);
    return TRUE;
}

/*==========================================================================*
 * Object
 *==========================================================================*/

static
void
nxp_i2c_config_load(
    NxpI2cConfig* c)
{
    GKeyFile* k = g_key_file_new();

    c->i2c = g_strdup("/dev/nfc-i2c");
    c->address = 0x28;
    c->gpiochip = g_strdup("/dev/nfc-gpiochip");
    c->ven = 69;
    c->irq = 70;
    c->firmware = 31;
    c->init = g_strdup(NXP_I2C_INIT_FILE);
    if (g_key_file_load_from_file(k, NXP_I2C_CONFIG_FILE, 0, NULL)) {
        char* s;

#define GET_STR(key, field) \
        if ((s = g_key_file_get_string(k, NXP_I2C_CONFIG_GROUP, key, NULL))) { \
            g_free(c->field); c->field = g_strstrip(s); }
#define GET_INT(key, field) \
        if ((s = g_key_file_get_string(k, NXP_I2C_CONFIG_GROUP, key, NULL))) { \
            c->field = (int) g_ascii_strtoll(g_strstrip(s), NULL, 0); g_free(s); }
        GET_STR("i2c", i2c);
        GET_INT("address", address);
        GET_STR("gpiochip", gpiochip);
        GET_INT("ven", ven);
        GET_INT("irq", irq);
        GET_INT("firmware", firmware);
        GET_STR("init", init);
#undef GET_STR
#undef GET_INT
    }
    g_key_file_unref(k);
}

static
NfcAdapter*
nxp_i2c_adapter_new(
    void)
{
    return NFC_ADAPTER(g_object_new(THIS_TYPE, NULL));
}

static
void
nxp_i2c_adapter_init(
    NxpI2cAdapter* self)
{
    static const NciHalIoFunctions hal_io_functions = {
        .start = nxp_i2c_hal_io_start,
        .stop = nxp_i2c_hal_io_stop,
        .write = nxp_i2c_hal_io_write,
        .cancel_write = nxp_i2c_hal_io_cancel_write
    };

    self->i2c_fd = self->ven_fd = self->fw_fd = self->irq_fd = -1;
    nxp_i2c_config_load(&self->config);
    self->hal_io.fn = &hal_io_functions;
    nci_adapter_init_base(&self->adapter, &self->hal_io);
}

static
void
nxp_i2c_adapter_finalize(
    GObject* object)
{
    NxpI2cAdapter* self = THIS(object);

    nxp_i2c_adapter_close_io(self);
    nci_adapter_finalize_core(&self->adapter);
    g_free(self->config.i2c);
    g_free(self->config.gpiochip);
    g_free(self->config.init);
    G_OBJECT_CLASS(PARENT_CLASS)->finalize(object);
}

static
void
nxp_i2c_adapter_class_init(
    NxpI2cAdapterClass* klass)
{
    NfcAdapterClass* adapter_class = NFC_ADAPTER_CLASS(klass);

    klass->current_state_changed = nxp_i2c_adapter_current_state_changed;
    klass->next_state_changed = nxp_i2c_adapter_next_state_changed;
    adapter_class->submit_power_request = nxp_i2c_adapter_submit_power_request;
    adapter_class->cancel_power_request = nxp_i2c_adapter_cancel_power_request;
    G_OBJECT_CLASS(klass)->finalize = nxp_i2c_adapter_finalize;
}

/*==========================================================================*
 * Plugin
 *==========================================================================*/

typedef NfcPluginClass NxpI2cPluginClass;
typedef struct nxp_i2c_plugin {
    NfcPlugin parent;
    NfcManager* manager;
    NfcAdapter* adapter;
} NxpI2cPlugin;

#define PLUGIN_THIS(obj) G_TYPE_CHECK_INSTANCE_CAST(obj, \
    nxp_i2c_plugin_get_type(), NxpI2cPlugin)

GType nxp_i2c_plugin_get_type(void) G_GNUC_INTERNAL;
G_DEFINE_TYPE(NxpI2cPlugin, nxp_i2c_plugin, NFC_TYPE_PLUGIN)

static
gboolean
nxp_i2c_plugin_start(
    NfcPlugin* plugin,
    NfcManager* manager)
{
    NxpI2cPlugin* self = PLUGIN_THIS(plugin);

    self->manager = nfc_manager_ref(manager);
    self->adapter = nxp_i2c_adapter_new();
    nfc_manager_add_adapter(manager, self->adapter);
    return TRUE;
}

static
void
nxp_i2c_plugin_stop(
    NfcPlugin* plugin)
{
    NxpI2cPlugin* self = PLUGIN_THIS(plugin);

    if (self->adapter) {
        nfc_manager_remove_adapter(self->manager, self->adapter->name);
        nfc_adapter_unref(self->adapter);
        self->adapter = NULL;
    }
    if (self->manager) {
        nfc_manager_unref(self->manager);
        self->manager = NULL;
    }
}

static
void
nxp_i2c_plugin_init(
    NxpI2cPlugin* self)
{
}

static
void
nxp_i2c_plugin_class_init(
    NxpI2cPluginClass* klass)
{
    klass->start = nxp_i2c_plugin_start;
    klass->stop = nxp_i2c_plugin_stop;
}

static
NfcPlugin*
nxp_i2c_plugin_create(
    void)
{
    GDEBUG("Plugin loaded");
    return g_object_new(nxp_i2c_plugin_get_type(), NULL);
}

static GLogModule* const nxp_i2c_plugin_logs[] = {
    &GLOG_MODULE_NAME,
    &NCI_LOG_MODULE,
    &NCI_PLUGIN_LOG_MODULE,
    NULL
};

NFC_PLUGIN_DEFINE2(nxp_i2c, "NXP NCI over I2C", nxp_i2c_plugin_create,
    nxp_i2c_plugin_logs, 0)
