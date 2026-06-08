#ifndef STBOOTLOADER_H
#define STBOOTLOADER_H

#include "main.h"
#include <stdint.h>

/*
 * Host side of the STM32 system (ROM) bootloader UART protocol, AN3155.
 *
 * Minimal for now: just the initial sync handshake, used to prove the H7 can
 * enter and talk to a motor driver's ROM bootloader. Intended to grow into a
 * full UART flasher (Get / Write Memory / Erase / Go ...).
 *
 * Wire format per AN3155: 8 data bits + even parity + 1 stop. On STM32 HAL that
 * is WordLength = 9 bits (parity counts as the 9th bit) + Parity = EVEN.
 */

/* Single-byte protocol values. */
#define STBL_BYTE_INIT   0x7FU   /* host -> device: auto-baud / sync */
#define STBL_BYTE_ACK    0x79U   /* device -> host: accepted         */
#define STBL_BYTE_NACK   0x1FU   /* device -> host: rejected         */

/* Command bytes (each is sent followed by its XOR-complement 0xFF^cmd). */
#define STBL_CMD_GET           0x00U   /* Get version + supported command list */
#define STBL_CMD_GET_ID        0x02U   /* Get chip product ID (PID)            */
#define STBL_CMD_READ_MEM      0x11U   /* Read Memory                          */
#define STBL_CMD_GO            0x21U   /* Go (jump to user code)               */
#define STBL_CMD_WRITE_MEM     0x31U   /* Write Memory                         */
#define STBL_CMD_ERASE_LEGACY  0x43U   /* legacy Erase Memory                  */
#define STBL_CMD_ERASE_EXT     0x44U   /* extended Erase Memory                */

/* Flash geometry for the STSPIN32F0 (STM32F0 core): 32 KB at this base. */
#define STBL_FLASH_BASE        0x08000000U

typedef enum {
    STBL_ACK,        /* got 0x79 (also used as the all-good result of a command) */
    STBL_NACK,       /* got 0x1F */
    STBL_TIMEOUT,    /* no reply within the receive window */
    STBL_ERR         /* UART error, or an unexpected byte */
} stbl_result_t;

/* Human-readable form of a result code, for logging. */
const char *stbl_result_str(stbl_result_t r);

/*
 * Send the 0x7F sync byte exactly once and read one reply byte.
 *
 * Pending/stale RX is flushed first so the byte we read is the response to THIS
 * 0x7F. Returns STBL_ACK on 0x79, STBL_NACK on 0x1F, STBL_TIMEOUT if nothing
 * arrives, STBL_ERR on a UART error or any other byte.
 */
stbl_result_t stbl_sync(UART_HandleTypeDef *huart);

/*
 * Send one command as the AN3155 pair {cmd, 0xFF ^ cmd} and read the reply byte.
 * Returns STBL_ACK on 0x79, STBL_NACK on 0x1F, STBL_TIMEOUT if nothing arrives,
 * STBL_ERR on a UART error or any other byte.
 */
stbl_result_t stbl_send_cmd(UART_HandleTypeDef *huart, uint8_t cmd);

/*
 * GET-ID (0x02): read the 12-bit chip product ID.
 *
 * Reply sequence: ACK, N (count-1, == 0x01 for the 2-byte PID), the PID bytes
 * MSB first, then ACK. On STBL_ACK *pPid holds the 12-bit PID; on any other
 * result *pPid is 0. pPid may be NULL.
 */
stbl_result_t stbl_get_id(UART_HandleTypeDef *huart, uint16_t *pPid);

/*
 * GET (0x00): read the bootloader version and the supported command list.
 *
 * Reply sequence: ACK, N, then N+1 bytes between the two ACKs — the version
 * byte followed by N command bytes — then ACK. On STBL_ACK, *pVersion holds the
 * raw version byte (e.g. 0x31 = v3.1) and *pExtendedErase is 1 if extended erase
 * (0x44) is in the command list, 0 if only legacy erase (0x43). Both out-params
 * may be NULL and are zeroed on any non-ACK result.
 */
stbl_result_t stbl_get(UART_HandleTypeDef *huart, uint8_t *pVersion, uint8_t *pExtendedErase);

/*
 * Extended mass-erase (0x44): erase the whole user flash on huart.
 *
 * Sends {0x44, 0xBB}, waits ACK, then the global-erase special code
 * {0xFF, 0xFF, 0x00}, and waits a SECOND ACK that only arrives once the flash
 * erase has physically completed (hence a multi-second receive window).
 * Returns STBL_ACK on success, else STBL_NACK / STBL_TIMEOUT / STBL_ERR.
 */
stbl_result_t stbl_mass_erase(UART_HandleTypeDef *huart);

/*
 * Read Memory (0x11): read up to 128 bytes from addr into buf, over huart.
 * Returns STBL_ACK on success (buf filled), else a non-ACK result.
 */
stbl_result_t stbl_read_memory(UART_HandleTypeDef *huart, uint32_t addr, uint8_t *buf, uint8_t len);

/*
 * Write Memory (0x31): write len bytes (multiple of 4, <= 128) from data to
 * addr over huart. Flash must be erased first. Returns STBL_ACK on success.
 */
stbl_result_t stbl_write_memory(UART_HandleTypeDef *huart, uint32_t addr, const uint8_t *data, uint8_t len);

/*
 * Go (0x21): jump to user code at address over huart. Sends {0x21, 0xDE}, waits
 * ACK, then the address MSB-first + XOR checksum, and waits a final ACK. After
 * this the driver runs the application and is no longer in the bootloader.
 */
stbl_result_t stbl_go(UART_HandleTypeDef *huart, uint32_t address);

/* Outcome of stbl_program_image(): an overall status plus per-stage flags. */
typedef struct {
    stbl_result_t status;  /* STBL_ACK if erase+write completed; else failing code */
    uint8_t erase_ok;      /* mass-erase ACKed                                    */
    uint8_t write_ok;      /* every chunk write ACKed                             */
    uint8_t verified;      /* full read-back exactly matched the image            */
} stbl_prog_result_t;

/*
 * Program a raw image into flash and verify it, over huart: mass-erase, write
 * len bytes from data starting at base in <=128-byte chunks (a final partial
 * chunk is padded up to a multiple of 4 with 0xFF, as Write Memory requires),
 * then read the whole image back in <=128-byte chunks and compare. Does NOT
 * issue Go. Returns per-stage flags; .verified is meaningful only when .write_ok.
 */
stbl_prog_result_t stbl_program_image(UART_HandleTypeDef *huart, uint32_t base, const uint8_t *data, uint32_t len);

#endif /* STBOOTLOADER_H */
