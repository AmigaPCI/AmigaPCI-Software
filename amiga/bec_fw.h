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

#ifndef _BEC_FW_H
#define _BEC_FW_H

#define FW_READ_CHUNK       (8 << 10)  // Bytes per BEC_CMD_FW_READ
#define FW_WRITE_CHUNK      64         // Bytes per BEC_CMD_FW_WRITE

/* Size of the buffer which must be provided to fw_read_chunk() */
#define FW_READ_BUF_SIZE    (sizeof (bec_fw_rw_t) + FW_READ_CHUNK)

/* Status of firmware routines */
#define FW_STATUS_OK          0   // Success
#define FW_STATUS_STOPPED     1   // Stopped by the progress callback
#define FW_STATUS_MSG         2   // BEC message failure (fwd_rc)
#define FW_STATUS_BAD_REPLY   3   // BEC reply was not as expected
#define FW_STATUS_NO_MEM      4   // Memory allocation failure
#define FW_STATUS_MISMATCH    5   // Firmware does not match the image
#define FW_STATUS_NO_INFO     6   // Firmware info not found in image
#define FW_STATUS_NO_VERSION  7   // Version string not found in image
#define FW_STATUS_BAD_VERSION 8   // Version string could not be parsed
#define FW_STATUS_NO_UPDATER  9   // Firmware updater did not start
#define FW_STATUS_IN_UPDATER  10  // Firmware updater is still running

/*
 * Details of the most recent firmware operation, for the caller to report.
 */
typedef struct {
    uint        fwd_offset;       // Firmware offset of the failed transfer
    uint        fwd_rc;           // BEC message status (bec_err())
    uint        fwd_rlen;         // Bad reply: length of the reply
    uint        fwd_roffset;      // Bad reply: offset in the reply
    uint        fwd_rsize;        // Bad reply: data size in the reply
    uint        fwd_retries;      // Transfers which had to be retried
    uint        fwd_miscompares;  // Verify: count of bytes which differ
    uint        fwd_first_bad;    // Verify: offset of first difference
    const char *fwd_version;      // Version string which failed to parse
} fw_diag_t;

/*
 * Progress callback for long operations. It is called before each
 * transfer, and may update the display and check for user abort.
 * done and total are in bytes. Return 0 to continue, or non-zero to stop
 * the operation, which then returns FW_STATUS_STOPPED. A final call is
 * made with done == total when all transfers have completed.
 */
typedef uint (*fw_progress_t)(uint done, uint total, void *arg);

extern fw_diag_t fw_diag;

int  fw_in_updater(const bec_id_t *id);
int  fw_id_match(const bec_id_t *id1, const bec_id_t *id2);
uint fw_identify(bec_id_t *id);
uint fw_file_identify(const uint8_t *buf, uint buf_size, bec_id_t *id);
uint fw_read_chunk(uint offset, uint fw_size, uint8_t *rbuf);
uint fw_verify_image(const uint8_t *fbuf, uint fw_size,
                     fw_progress_t progress, void *arg);
uint fw_write_image(const uint8_t *fbuf, uint fw_size,
                    fw_progress_t progress, void *arg);
uint fw_updater_start(bec_id_t *id);
uint fw_updater_finish(bec_id_t *id);

#endif /* _BEC_FW_H */
