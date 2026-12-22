/*
 * BEC firmware identify, read, verify, and write (update) routines,
 * shared by bec and BECTool.
 *
 * None of these routines print anything. Status is returned to the caller,
 * and details of a failure are left in fw_diag for the caller to report.
 *
 * Copyright 2025 Chris Hooper. This program and source may be used
 * and distributed freely, for any purpose which benefits the Amiga
 * community. Commercial use of the binary, source, or algorithms requires
 * prior written approval from Chris Hooper <amiga@cdh.eebugs.com>.
 * All redistributions must retain this Copyright notice.
 *
 * DISCLAIMER: THE SOFTWARE IS PROVIDED "AS-IS", WITHOUT ANY WARRANTY.
 * THE AUTHOR ASSUMES NO LIABILITY FOR ANY DAMAGE ARISING OUT OF THE USE
 * OR MISUSE OF THIS UTILITY OR INFORMATION REPORTED BY THIS UTILITY.
 */

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <exec/types.h>
#include <exec/memory.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include "util.h"
#include "../fw/bec_cmd.h"
#include "becmsg.h"
#include "bec_fw.h"

#define FW_READ_RETRIES     5            // Attempts per firmware read transfer
#define FW_WRITE_RETRIES    5            // Attempts per firmware write transfer
#define FW_WRITE_REPLY_MS   600          // Added reply time for sector erase
#define FW_INFO_MAGIC       0x42454346   // "BECF" firmware info structure
#define FW_INFO_MIN_SIZE    20           // Minimum firmware info struct size
#define STM32_FLASH_BASE    0x08000000   // BEC flash address of firmware
#define FW_UPDATER_SERIAL   "Updater"    // Serial reported by the updater
#define FW_REBOOT_POLLS     50           // New firmware start checks (~10 sec)

fw_diag_t fw_diag;

/*
 * fw_le32
 * -------
 * Returns the little-endian (STM32 order) 32-bit value at the specified
 * buffer location.
 */
static uint32_t
fw_le32(const uint8_t *buf)
{
    return (buf[0] | (buf[1] << 8) | (buf[2] << 16) |
            ((uint32_t) buf[3] << 24));
}

/*
 * fw_in_updater
 * -------------
 * Returns non-zero if the BEC ID indicates that the firmware updater
 * is running instead of the normal BEC firmware.
 */
int
fw_in_updater(const bec_id_t *id)
{
    return (strcmp(id->bid_serial, FW_UPDATER_SERIAL) == 0);
}

/*
 * fw_id_match
 * -----------
 * Returns TRUE if the firmware identity fields of two bec_id_t match.
 */
int
fw_id_match(const bec_id_t *id1, const bec_id_t *id2)
{
    return ((memcmp(id1->bid_version, id2->bid_version,
                    sizeof (id1->bid_version)) == 0) &&
            (memcmp(id1->bid_date, id2->bid_date,
                    sizeof (id1->bid_date)) == 0) &&
            (memcmp(id1->bid_time, id2->bid_time, 3) == 0) &&
            (id1->bid_size == id2->bid_size));
}

/*
 * fw_identify
 * -----------
 * Issue BEC_CMD_ID to the BEC. Returns the message status, which is
 * 0 on success.
 */
uint
fw_identify(bec_id_t *id)
{
    uint rlen;

    memset(id, 0, sizeof (*id));
    return (send_cmd_retry(BEC_CMD_ID, NULL, 0, id, sizeof (*id), &rlen));
}

/*
 * fw_file_identify
 * ----------------
 * Locate the firmware info structure (FW_INFO_MAGIC) in a firmware image
 * read from disk, then fill in the version, build date/time, and size
 * fields of the supplied bec_id_t from it, as BEC_CMD_ID would report
 * for that firmware.
 *
 * Returns FW_STATUS_OK on success. Otherwise, the image does not appear
 * to be valid: FW_STATUS_NO_INFO, FW_STATUS_NO_VERSION, or
 * FW_STATUS_BAD_VERSION (the string is then in fw_diag.fwd_version).
 */
uint
fw_file_identify(const uint8_t *buf, uint buf_size, bec_id_t *id)
{
    uint        off;
    uint        vptr_off;
    uint        str_off = 0;
    uint        ver[2];
    uint        date[3];
    uint        time[3];
    uint32_t    fi_struct_size;
    uint32_t    fi_fw_size = 0;
    const char *str;
    const char *built;

    if (buf_size < FW_INFO_MIN_SIZE)
        return (FW_STATUS_NO_INFO);
    for (off = 0; off + FW_INFO_MIN_SIZE <= buf_size; off += 4) {
        if (fw_le32(buf + off) != FW_INFO_MAGIC)
            continue;
        fi_struct_size = fw_le32(buf + off + 4);
        fi_fw_size     = fw_le32(buf + off + 16);
        if ((fw_le32(buf + off + 8) == STM32_FLASH_BASE + off) &&
            (fi_struct_size >= FW_INFO_MIN_SIZE) &&
            (fi_fw_size <= buf_size) &&
            (off + fi_struct_size <= fi_fw_size)) {
            break;
        }
    }
    if (off + FW_INFO_MIN_SIZE > buf_size)
        return (FW_STATUS_NO_INFO);

    /* fi_version_str is the flash address of a pointer to version_str */
    vptr_off = fw_le32(buf + off + 12) - STM32_FLASH_BASE;
    if ((vptr_off > buf_size - 4) ||
        ((str_off = fw_le32(buf + vptr_off) - STM32_FLASH_BASE) >=
         buf_size) ||
        (memchr(buf + str_off, '\0', buf_size - str_off) == NULL)) {
        return (FW_STATUS_NO_VERSION);
    }

    /* Format: "Version 1.0+ built YYYY-MM-DD HH:MM:SS" */
    str = (const char *) buf + str_off;
    built = strstr(str, " built ");
    if ((sscanf(str, "Version %u.%u", &ver[0], &ver[1]) != 2) ||
        (built == NULL) ||
        (sscanf(built, " built %u-%u-%u %u:%u:%u", &date[0], &date[1],
                &date[2], &time[0], &time[1], &time[2]) != 6)) {
        fw_diag.fwd_version = str;
        return (FW_STATUS_BAD_VERSION);
    }

    memset(id, 0, sizeof (*id));
    id->bid_version[0] = ver[0];
    id->bid_version[1] = ver[1];
    id->bid_date[0]    = date[0] / 100;
    id->bid_date[1]    = date[0] % 100;
    id->bid_date[2]    = date[1];
    id->bid_date[3]    = date[2];
    id->bid_time[0]    = time[0];
    id->bid_time[1]    = time[1];
    id->bid_time[2]    = time[2];
    id->bid_size       = fi_fw_size;
    return (FW_STATUS_OK);
}

/*
 * fw_read_chunk
 * -------------
 * Read up to FW_READ_CHUNK bytes of BEC firmware at the specified offset
 * using BEC_CMD_FW_READ. The reply header is placed at the start of rbuf,
 * which must be FW_READ_BUF_SIZE bytes, followed by the data. The BEC
 * may return less data than requested.
 *
 * Returns the number of bytes read, or 0 on failure. Following a failure,
 * fw_diag.fwd_rc is the message status, or is 0 if the reply was bad.
 * fw_diag.fwd_retries is incremented for each transfer which is retried.
 */
uint
fw_read_chunk(uint offset, uint fw_size, uint8_t *rbuf)
{
    bec_fw_rw_t  req;
    bec_fw_rw_t *rhdr = (bec_fw_rw_t *) rbuf;
    uint         rlen = 0;
    uint         len;
    uint         rc = 0;
    uint         tries;

    memset(&req, 0, sizeof (req));
    req.bfrw_offset = offset;
    len = fw_size - offset;
    if (len > FW_READ_CHUNK)
        len = FW_READ_CHUNK;
    req.bfrw_size = len;

    fw_diag.fwd_offset = offset;

    /* Reads have no side effects, so retry any failure */
    for (tries = 0; tries < FW_READ_RETRIES; tries++) {
        rc = send_cmd_retry(BEC_CMD_FW_READ, &req, sizeof (req),
                            rbuf, FW_READ_BUF_SIZE, &rlen);
        if (rc == 0)
            break;
        fw_diag.fwd_retries++;
    }
    fw_diag.fwd_rc = rc;
    if (rc != 0)
        return (0);

    len = rhdr->bfrw_size;
    if ((rlen < sizeof (*rhdr)) || (len == 0) ||
        (len > rlen - sizeof (*rhdr)) || (len > fw_size - offset) ||
        (rhdr->bfrw_offset != offset)) {
        fw_diag.fwd_rlen    = rlen;
        fw_diag.fwd_roffset = rhdr->bfrw_offset;
        fw_diag.fwd_rsize   = len;
        return (0);
    }
    return (len);
}

/*
 * fw_verify_image
 * ---------------
 * Read the BEC firmware with BEC_CMD_FW_READ and compare it with the
 * firmware image in memory.
 *
 * Returns FW_STATUS_OK if the firmware matches. FW_STATUS_MISMATCH is
 * returned if it differs, with the number of bytes which differ and the
 * offset of the first in fw_diag.
 */
uint
fw_verify_image(const uint8_t *fbuf, uint fw_size, fw_progress_t progress,
                void *arg)
{
    uint8_t *rbuf;
    uint     offset;
    uint     pos;
    uint     len;
    uint     status = FW_STATUS_OK;

    memset(&fw_diag, 0, sizeof (fw_diag));
    rbuf = AllocMem(FW_READ_BUF_SIZE, MEMF_PUBLIC);
    if (rbuf == NULL)
        return (FW_STATUS_NO_MEM);

    for (offset = 0; offset < fw_size; offset += len) {
        if ((progress != NULL) && progress(offset, fw_size, arg)) {
            status = FW_STATUS_STOPPED;
            break;
        }
        len = fw_read_chunk(offset, fw_size, rbuf);
        if (len == 0) {
            status = (fw_diag.fwd_rc != 0) ? FW_STATUS_MSG :
                                             FW_STATUS_BAD_REPLY;
            break;
        }
        for (pos = 0; pos < len; pos++) {
            if (rbuf[sizeof (bec_fw_rw_t) + pos] != fbuf[offset + pos]) {
                if (fw_diag.fwd_miscompares++ == 0)
                    fw_diag.fwd_first_bad = offset + pos;
            }
        }
    }
    FreeMem(rbuf, FW_READ_BUF_SIZE);

    if (status == FW_STATUS_OK) {
        if (progress != NULL)
            (void) progress(fw_size, fw_size, arg);
        if (fw_diag.fwd_miscompares != 0)
            status = FW_STATUS_MISMATCH;
    }
    return (status);
}

/*
 * fw_write_image
 * --------------
 * Send a firmware image to the BEC firmware updater, which must already
 * be running (see fw_updater_start()), with BEC_CMD_FW_WRITE.
 *
 * Returns FW_STATUS_OK on success. On any failure, the updater is still
 * running and the firmware in BEC flash is incomplete.
 */
uint
fw_write_image(const uint8_t *fbuf, uint fw_size, fw_progress_t progress,
               void *arg)
{
    bec_fw_rw_t  rhdr;
    bec_fw_rw_t *req;
    uint8_t      wbuf[sizeof (bec_fw_rw_t) + FW_WRITE_CHUNK];
    uint         offset;
    uint         rlen;
    uint         len;
    uint         rc = 0;
    uint         tries;
    uint         status = FW_STATUS_OK;

    memset(&fw_diag, 0, sizeof (fw_diag));

    req = (bec_fw_rw_t *) wbuf;
    for (offset = 0; offset < fw_size; offset += len) {
        if ((progress != NULL) && progress(offset, fw_size, arg)) {
            status = FW_STATUS_STOPPED;
            break;
        }
        len = fw_size - offset;
        if (len > FW_WRITE_CHUNK)
            len = FW_WRITE_CHUNK;
        memset(req, 0, sizeof (*req));
        req->bfrw_offset = offset;
        req->bfrw_size = len;
        memcpy(wbuf + sizeof (*req), fbuf + offset, len);
        fw_diag.fwd_offset = offset;

        /*
         * The updater may erase a flash sector before it programs the
         * data and replies. Writes may safely be repeated.
         */
        for (tries = 0; tries < FW_WRITE_RETRIES; tries++) {
            bec_rx_timeout = FW_WRITE_REPLY_MS;
            rc = send_cmd_retry(BEC_CMD_FW_WRITE, wbuf, sizeof (*req) + len,
                                &rhdr, sizeof (rhdr), &rlen);
            bec_rx_timeout = 0;
            if (rc == 0)
                break;
            fw_diag.fwd_retries++;
        }
        fw_diag.fwd_rc = rc;
        if (rc != 0) {
            status = FW_STATUS_MSG;
            break;
        }
        if ((rlen < sizeof (rhdr)) || (rhdr.bfrw_offset != offset) ||
            (rhdr.bfrw_size != len)) {
            fw_diag.fwd_rlen    = rlen;
            fw_diag.fwd_roffset = rhdr.bfrw_offset;
            fw_diag.fwd_rsize   = rhdr.bfrw_size;
            status = FW_STATUS_BAD_REPLY;
            break;
        }
    }

    if ((status == FW_STATUS_OK) && (progress != NULL))
        (void) progress(fw_size, fw_size, arg);
    return (status);
}

/*
 * fw_updater_start
 * ----------------
 * Start the BEC firmware updater with BEC_CMD_FW_UNLOCK, then confirm
 * with BEC_CMD_ID that it is running. The updater's ID is returned in id.
 *
 * Returns FW_STATUS_OK on success, FW_STATUS_MSG (with fw_diag.fwd_rc) if
 * the BEC did not answer, or FW_STATUS_NO_UPDATER if the BEC is still
 * running its normal firmware.
 */
uint
fw_updater_start(bec_id_t *id)
{
    uint rc;

    rc = send_cmd(BEC_CMD_FW_UNLOCK, NULL, 0, NULL, 0, NULL);
    Delay(2);
    if (rc == 0)
        rc = fw_identify(id);
    fw_diag.fwd_rc = rc;
    if (rc != 0)
        return (FW_STATUS_MSG);
    if (!fw_in_updater(id))
        return (FW_STATUS_NO_UPDATER);
    return (FW_STATUS_OK);
}

/*
 * fw_updater_finish
 * -----------------
 * Restart the BEC in its (new) firmware with BEC_CMD_FW_LOCK, and wait
 * up to about 10 seconds for that firmware to answer BEC_CMD_ID. The
 * ID of the running firmware is returned in id.
 *
 * Returns FW_STATUS_OK on success, FW_STATUS_MSG (with fw_diag.fwd_rc) if
 * the BEC did not answer, or FW_STATUS_IN_UPDATER if the BEC is still
 * running the firmware updater.
 */
uint
fw_updater_finish(bec_id_t *id)
{
    uint rc;
    uint rlen;
    uint tries;

    rc = send_cmd(BEC_CMD_FW_LOCK, NULL, 0, NULL, 0, NULL);
    fw_diag.fwd_rc = rc;
    if (rc != 0)
        return (FW_STATUS_MSG);

    /* BEC needs time to reboot */
    Delay(5);  // 100 msec

    for (tries = 0; tries < FW_REBOOT_POLLS; tries++) {
        if (tries > 0)
            Delay(2);
        memset(id, 0, sizeof (*id));
        rc = send_cmd(BEC_CMD_ID, NULL, 0, id, sizeof (*id), &rlen);
        if ((rc == 0) && !fw_in_updater(id))
            break;
    }
    fw_diag.fwd_rc = rc;
    if (rc != 0)
        return (FW_STATUS_MSG);
    if (fw_in_updater(id))
        return (FW_STATUS_IN_UPDATER);
    return (FW_STATUS_OK);
}
