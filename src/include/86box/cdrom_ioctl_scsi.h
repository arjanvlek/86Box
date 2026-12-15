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
#ifndef CDROM_IOCTL_SCSI_H
#define CDROM_IOCTL_SCSI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The limit for one command, in ms. A drive is reset when it reaches this limit. */
#define IOCTL_CMD_TIMEOUT 6000
/* Do not start a second attempt with less time than this, in ms. */
#define IOCTL_CMD_MIN_TIME 1000

typedef struct ioctl_cmd_result_t {
    int      sent;      /* The host accepted the command and reported its end. */
    int      completed; /* The drive completed the command, possibly with an error. */
    int      gone;      /* The drive is no longer connected. */
    uint8_t  status;    /* SCSI status, 0 = GOOD. */
    uint32_t received;  /* Number of bytes that the drive really sent. */
    uint8_t  sense[18];
} ioctl_cmd_result_t;

/* Access to one drive. The tests replace this with a simulated drive. */
typedef struct ioctl_transport_t {
    void *priv;
    /* Send one command that reads "len" bytes (0 = no data), and wait for its end.
       "data" is always aligned to 16 bytes. */
    void (*command)(void *priv, const uint8_t *cdb, int cdb_len, uint8_t *data, uint32_t len,
                    uint32_t timeout_ms, ioctl_cmd_result_t *res);
    /* Monotonic time in ms. */
    uint64_t (*now)(void *priv);
    void (*sleep)(void *priv, uint32_t ms);
    /* Release the drive. No other function is called after this. */
    void (*close)(void *priv);
} ioctl_transport_t;

/*
 * Create the backend and set dev->ops. A NULL transport gives a valid backend for a
 * drive that is not available, which is always empty. Return NULL, with the transport
 * closed, only if there is not sufficient memory.
 */
extern void *ioctl_scsi_open(cdrom_t *dev, const ioctl_transport_t *transport);

#ifdef __cplusplus
}
#endif

#endif /* CDROM_IOCTL_SCSI_H */
