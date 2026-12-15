/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Host optical drive backend on top of a platform-specific
 *          function that sends one SCSI command.
 *
 * Authors: Arjan Vlek,
 *          Claude (Opus 5.5)
 *
 *          Copyright 2026 Arjan Vlek.
 */
#ifdef ENABLE_IOCTL_LOG
#include <stdarg.h>
#endif
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/cdrom.h>
#include <86box/log.h>
#include <86box/plat_unused.h>
#include <86box/scsi_device.h>
#include <86box/thread.h>
#include <86box/cdrom_ioctl_scsi.h>
#include <86box/cdrom_ioctl_toc.h>

#define SUBCHANNEL_SIZE    96
#define FULL_SECTOR_SIZE   (RAW_SECTOR_SIZE + SUBCHANNEL_SIZE)
/* READ CD returns the main data and 16 bytes of formatted Q. */
#define READ_CD_SIZE       (RAW_SECTOR_SIZE + 16)
/* Read the Q data at the current position, without the main data. */
#define SECTOR_CURRENT_POS 0xffffffff

/* A disc needs approximately 8 seconds to start. */
#define READY_TIMEOUT      15000
#define READY_INTERVAL     250

typedef struct ioctl_t {
    cdrom_t          *dev;
    void             *log;
    ioctl_transport_t drive;
    int               connected;
    atomic_int        ready; /* The disc data is valid, and the disc is still the same. */
    mutex_t          *cmd_mutex;
    ioctl_toc_t       toc;
} ioctl_t;

typedef enum cmd_status_t {
    CMD_OK = 0,
    CMD_ERROR,
    CMD_ATTENTION,   /* Sense 6, but not a disc change. */
    CMD_DISC_CHANGED,
    CMD_NO_DISC,
    CMD_NOT_READY,   /* The disc is starting. */
    CMD_GONE
} cmd_status_t;

#ifdef ENABLE_IOCTL_LOG
int ioctl_do_log = ENABLE_IOCTL_LOG;

static void
ioctl_log(void *priv, const char *fmt, ...)
{
    if (ioctl_do_log) {
        va_list ap;
        va_start(ap, fmt);
        log_out(priv, fmt, ap);
        va_end(ap);
    }
}
#else
#    define ioctl_log(priv, fmt, ...)
#endif

/*
 * Send one command. "min_len" is the number of bytes that are necessary for a useful
 * result. A command can fail with an incorrect number of bytes and without sense data.
 */
static cmd_status_t
send_command(const ioctl_t *ioctl, const uint8_t *cdb, const int cdb_len, uint8_t *data,
             const uint32_t len, const uint32_t min_len, const uint32_t timeout, uint32_t *received)
{
    ioctl_cmd_result_t res = { 0 };
    cmd_status_t       ret = CMD_ERROR;

    if (len > 0)
        memset(data, 0x00, len);

    ioctl->drive.command(ioctl->drive.priv, cdb, cdb_len, data, len, timeout, &res);

    /* Never use more than the buffer holds. */
    if (res.received > len)
        res.received = len;
    if (received != NULL)
        *received = res.received;

    const uint8_t key  = res.sense[2] & 0x0f;
    const uint8_t asc  = res.sense[12];

    if (res.gone)
        ret = CMD_GONE;
    else if (res.sent && res.completed) {
        if (res.status == 0)
            ret = (res.received >= min_len) ? CMD_OK : CMD_ERROR;
        else if (key == SENSE_UNIT_ATTENTION)
            ret = (asc == ASC_MEDIUM_MAY_HAVE_CHANGED) ? CMD_DISC_CHANGED : CMD_ATTENTION;
        else if ((key == SENSE_NOT_READY) && (asc == ASC_MEDIUM_NOT_PRESENT))
            ret = CMD_NO_DISC;
        else if ((key == SENSE_NOT_READY) && (asc == 0x04))
            ret = CMD_NOT_READY;
    }

    if (ret != CMD_OK)
        ioctl_log(ioctl->log, "Command %02X failed: sent=%i completed=%i status=%02X received=%u "
                  "sense=%X/%02X/%02X\n", cdb[0], res.sent, res.completed, res.status,
                  res.received, key, asc, res.sense[13]);

    return ret;
}

/* For commands at connection time, when a disc change report is still expected. */
static cmd_status_t
send_setup_command(const ioctl_t *ioctl, const uint8_t *cdb, const int cdb_len, uint8_t *data,
                   const uint32_t len, const uint32_t min_len, uint32_t *received)
{
    cmd_status_t ret = CMD_ERROR;

    for (int i = 0; i < 3; i++) {
        ret = send_command(ioctl, cdb, cdb_len, data, len, min_len, IOCTL_CMD_TIMEOUT, received);
        if ((ret != CMD_ATTENTION) && (ret != CMD_DISC_CHANGED))
            break;
    }

    return ret;
}

static int
wait_until_ready(const ioctl_t *ioctl)
{
    const uint8_t  cdb[6] = { GPCMD_TEST_UNIT_READY };
    const uint64_t start  = ioctl->drive.now(ioctl->drive.priv);

    while (1) {
        const cmd_status_t ret = send_setup_command(ioctl, cdb, 6, NULL, 0, 0, NULL);

        if (ret != CMD_NOT_READY)
            return ret == CMD_OK;
        if ((ioctl->drive.now(ioctl->drive.priv) - start) >= READY_TIMEOUT)
            return 0;

        ioctl->drive.sleep(ioctl->drive.priv, READY_INTERVAL);
    }
}

/* Very old drives have no GET CONFIGURATION. These are always CD drives. */
static int
is_cd(const ioctl_t *ioctl)
{
    const uint8_t cdb[10] = { GPCMD_GET_CONFIGURATION, 0, 0, 0, 0, 0, 0, 0, 8, 0 };
    _Alignas(16) uint8_t buf[8];

    if (send_setup_command(ioctl, cdb, 10, buf, sizeof(buf), sizeof(buf), NULL) != CMD_OK)
        return 1;

    const int profile = (buf[6] << 8) | buf[7];

    ioctl_log(ioctl->log, "Disc profile %04X\n", profile);

    return profile < 0x0010;
}

static int
read_toc(ioctl_t *ioctl)
{
    uint8_t  cdb[10]  = { GPCMD_READ_TOC_PMA_ATIP, 0x02 }; /* MSF */
    uint8_t *buf      = (uint8_t *) malloc(IOCTL_TOC_BUF_SIZE);
    uint32_t received = 0;
    int      ret;

    if (buf == NULL)
        return 0;

    cdb[7] = (IOCTL_TOC_BUF_SIZE >> 8) & 0xff;
    cdb[8] = IOCTL_TOC_BUF_SIZE & 0xff;

    /* Format 2, from session 1. */
    cdb[2] = 0x02;
    cdb[6] = 0x01;
    ret    = (send_setup_command(ioctl, cdb, 10, buf, IOCTL_TOC_BUF_SIZE, 4, &received) == CMD_OK) &&
             ioctl_toc_parse_full(&ioctl->toc, buf, received);

    if (!ret) {
        ioctl_log(ioctl->log, "No full table of contents, all tracks are in session 1\n");

        /* Format 0, from track 1. */
        cdb[2] = 0x00;
        ret    = (send_setup_command(ioctl, cdb, 10, buf, IOCTL_TOC_BUF_SIZE, 4, &received) == CMD_OK) &&
                 ioctl_toc_parse_normal(&ioctl->toc, buf, received);
    }

    free(buf);

    return ret;
}

static void
read_disc_data(ioctl_t *ioctl)
{
    if (!wait_until_ready(ioctl))
        ioctl_log(ioctl->log, "No disc, or the disc is not ready\n");
    else if (!is_cd(ioctl))
        ioctl_log(ioctl->log, "This disc type is not supported\n");
    else if (!read_toc(ioctl))
        ioctl_log(ioctl->log, "The table of contents is not readable\n");
    else
        atomic_store(&ioctl->ready, 1);
}

/* Shared functions (cdrom_ops_t interface). */
static int
ioctl_get_track_info(const void *local, const uint32_t track, const int end, track_info_t *ti)
{
    const ioctl_t *ioctl = (const ioctl_t *) local;

    return ioctl_toc_get_track_info(&ioctl->toc, track, end, ti);
}

static void
ioctl_get_raw_track_info(const void *local, int *num, uint8_t *rti)
{
    const ioctl_t *ioctl = (const ioctl_t *) local;

    *num = ioctl->toc.num;
    memcpy(rti, ioctl->toc.rti, (size_t) ioctl->toc.num * sizeof(raw_track_info_t));
}

/*
 * Return 1 on success, -1 for a read error and 0 if there is no disc. The audio code of
 * the core continues after a -1 and stops after a 0.
 */
static int
ioctl_read_sector(const void *local, uint8_t *buffer, const uint32_t sector)
{
    ioctl_t       *ioctl    = (ioctl_t *) local;
    const int      sub_only = (sector == SECTOR_CURRENT_POS);
    const uint32_t lba      = sub_only ? ioctl->dev->seek_pos : sector;
    cmd_status_t   status   = CMD_NO_DISC;
    int            ret;
    _Alignas(16) uint8_t data[READ_CD_SIZE];

    /* READ CD, 1 sector: all main data and the formatted Q data. */
    const uint8_t cdb[12] = { GPCMD_READ_CD, 0,
                              (lba >> 24) & 0xff, (lba >> 16) & 0xff, (lba >> 8) & 0xff, lba & 0xff,
                              0, 0, 1, 0xf8, 0x02, 0 };

    /* The emulation thread and the CD audio thread both read sectors. */
    if (ioctl->connected)
        thread_wait_mutex(ioctl->cmd_mutex);

    if (atomic_load(&ioctl->ready)) {
        const uint64_t start = ioctl->drive.now(ioctl->drive.priv);

        status = send_command(ioctl, cdb, 12, data, READ_CD_SIZE, READ_CD_SIZE,
                              IOCTL_CMD_TIMEOUT, NULL);

        if (status == CMD_ATTENTION) {
            /* This occurs after a reset. Both attempts together must stay in the limit. */
            const uint64_t used = ioctl->drive.now(ioctl->drive.priv) - start;

            if ((used + IOCTL_CMD_MIN_TIME) <= IOCTL_CMD_TIMEOUT)
                status = send_command(ioctl, cdb, 12, data, READ_CD_SIZE, READ_CD_SIZE,
                                      (uint32_t) (IOCTL_CMD_TIMEOUT - used), NULL);
        }

        /* The table of contents is not valid for a different disc. */
        if ((status == CMD_DISC_CHANGED) || (status == CMD_NO_DISC) || (status == CMD_GONE))
            atomic_store(&ioctl->ready, 0);

        ioctl_log(ioctl->log, "Read LBA %u: status %i after %u ms\n", lba, status,
                  (unsigned) (ioctl->drive.now(ioctl->drive.priv) - start));
    }

    if (ioctl->connected)
        thread_release_mutex(ioctl->cmd_mutex);

    switch (status) {
        case CMD_OK:
            ret = 1;
            break;
        case CMD_DISC_CHANGED:
        case CMD_NO_DISC:
        case CMD_GONE:
            ret = 0;
            break;
        default:
            ret = -1;
            break;
    }

    if (ret > 0) {
        if (!sub_only)
            memcpy(buffer, data, RAW_SECTOR_SIZE);
        ioctl_q_expand(&buffer[RAW_SECTOR_SIZE], &data[RAW_SECTOR_SIZE]);
    } else if (sub_only)
        memset(&buffer[RAW_SECTOR_SIZE], 0x00, SUBCHANNEL_SIZE);
    else
        memset(buffer, 0x00, FULL_SECTOR_SIZE);

    return ret;
}

static uint8_t
ioctl_get_track_type(const void *local, const uint32_t sector)
{
    const ioctl_t *ioctl = (const ioctl_t *) local;

    return ioctl_toc_get_track_type(&ioctl->toc, sector);
}

static uint32_t
ioctl_get_last_block(const void *local)
{
    const ioctl_t *ioctl = (const ioctl_t *) local;

    return ioctl_toc_get_last_block(&ioctl->toc);
}

static int
ioctl_read_dvd_structure(UNUSED(const void *local), UNUSED(const uint8_t layer),
                         UNUSED(const uint8_t format), UNUSED(uint8_t *buffer),
                         UNUSED(uint32_t *info))
{
    /* Illegal request, incompatible medium: only CDs are supported. */
    return -0x00053002;
}

static int
ioctl_is_dvd(UNUSED(const void *local))
{
    return 0;
}

static int
ioctl_has_audio(const void *local)
{
    const ioctl_t *ioctl = (const ioctl_t *) local;

    return ioctl->toc.has_audio;
}

static int
ioctl_has_data(const void *local)
{
    const ioctl_t *ioctl = (const ioctl_t *) local;

    return ioctl->toc.has_data;
}

static int
ioctl_is_empty(const void *local)
{
    ioctl_t *ioctl = (ioctl_t *) local;

    return !atomic_load(&ioctl->ready);
}

static void
ioctl_close(void *local)
{
    ioctl_t *ioctl = (ioctl_t *) local;

    if (ioctl->connected) {
        /* Wait for an active read on the CD audio thread. */
        thread_wait_mutex(ioctl->cmd_mutex);
        atomic_store(&ioctl->ready, 0);
        thread_release_mutex(ioctl->cmd_mutex);

        ioctl->drive.close(ioctl->drive.priv);
    }

    thread_close_mutex(ioctl->cmd_mutex);
    log_close(ioctl->log);
    free(ioctl);
}

static const cdrom_ops_t ioctl_ops = {
    .get_track_info     = ioctl_get_track_info,
    .get_raw_track_info = ioctl_get_raw_track_info,
    .read_sector        = ioctl_read_sector,
    .get_track_type     = ioctl_get_track_type,
    .get_last_block     = ioctl_get_last_block,
    .read_dvd_structure = ioctl_read_dvd_structure,
    .is_dvd             = ioctl_is_dvd,
    .has_audio          = ioctl_has_audio,
    .has_data           = ioctl_has_data,
    .is_empty           = ioctl_is_empty,
    .close              = ioctl_close
};

/* Public functions. */
void *
ioctl_scsi_open(cdrom_t *dev, const ioctl_transport_t *transport)
{
    ioctl_t *ioctl = (ioctl_t *) calloc(1, sizeof(ioctl_t));
    mutex_t *mutex = thread_create_mutex();

    if ((ioctl == NULL) || (mutex == NULL)) {
        if (mutex != NULL)
            thread_close_mutex(mutex);
        free(ioctl);
        if (transport != NULL)
            transport->close(transport->priv);
        return NULL;
    }

    char n[64];

    snprintf(n, sizeof(n), "CD-ROM %i IOCtl", dev->id + 1);
    ioctl->log       = log_open(n);
    ioctl->dev       = dev;
    ioctl->cmd_mutex = mutex;
    atomic_init(&ioctl->ready, 0);

    if (transport != NULL) {
        ioctl->drive     = *transport;
        ioctl->connected = 1;
        read_disc_data(ioctl);
    }

    dev->ops = &ioctl_ops;

    return ioctl;
}
