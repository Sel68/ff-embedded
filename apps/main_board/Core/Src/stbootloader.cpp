#include "stbootloader.h"

/* Pure AN3155 protocol layer: every command takes the UART handle to drive, so
 * the same proven code flashes any motor driver's bootloader — no hardcoded
 * huart. The internal send/receive helpers all operate on the passed handle. */

/* Receive/transmit timeouts (ms). The 0x7F leaves quickly; the ROM bootloader
 * replies within a few bit-times, so a 200 ms read window is ample margin.
 * Mass-erase is the exception: its second ACK waits on the physical flash erase,
 * so that one read gets a multi-second window. */
#define STBL_TX_TIMEOUT_MS      100U
#define STBL_RX_TIMEOUT_MS      200U
#define STBL_ERASE_TIMEOUT_MS   2000U

/*
 * Drain any bytes already sitting in the RX path so a stale byte isn't mistaken
 * for the reply to the 0x7F we are about to send. A 0 ms timeout makes each read
 * non-blocking: HAL returns the byte if one is ready, else HAL_TIMEOUT at once.
 * Afterwards clear any error flags the drain may have surfaced (ORE/FE/NE/PE).
 */
static void stbl_flush_rx(UART_HandleTypeDef *huart)
{
    uint8_t junk;
    while (HAL_UART_Receive(huart, &junk, 1, 0) == HAL_OK)
    {
        /* discard */
    }
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
}

/* Read one reply byte (explicit timeout) and classify it as ACK/NACK. Returns
 * STBL_TIMEOUT if nothing arrives, STBL_ERR on a UART error or any other byte. */
static stbl_result_t stbl_read_ack_to(UART_HandleTypeDef *huart, uint32_t timeout_ms)
{
    uint8_t b = 0;
    HAL_StatusTypeDef st = HAL_UART_Receive(huart, &b, 1, timeout_ms);
    if (st == HAL_TIMEOUT)
    {
        return STBL_TIMEOUT;
    }
    if (st != HAL_OK)
    {
        return STBL_ERR;
    }
    if (b == STBL_BYTE_ACK)
    {
        return STBL_ACK;
    }
    if (b == STBL_BYTE_NACK)
    {
        return STBL_NACK;
    }
    return STBL_ERR;
}

/* Read one reply byte with the standard timeout. */
static stbl_result_t stbl_read_ack(UART_HandleTypeDef *huart)
{
    return stbl_read_ack_to(huart, STBL_RX_TIMEOUT_MS);
}

/* AN3155 frame checksum: XOR of all bytes. */
static uint8_t stbl_xor(const uint8_t *p, uint16_t n)
{
    uint8_t c = 0;
    for (uint16_t i = 0; i < n; i++)
    {
        c ^= p[i];
    }
    return c;
}

/* Read one data byte (std timeout). Maps a failed read to a result the caller
 * can return directly; on success stores the byte and returns STBL_ACK as a
 * generic "got it". */
static stbl_result_t stbl_read_data(UART_HandleTypeDef *huart, uint8_t *b)
{
    HAL_StatusTypeDef st = HAL_UART_Receive(huart, b, 1, STBL_RX_TIMEOUT_MS);
    if (st == HAL_TIMEOUT)
    {
        return STBL_TIMEOUT;
    }
    if (st != HAL_OK)
    {
        return STBL_ERR;
    }
    return STBL_ACK;
}

const char *stbl_result_str(stbl_result_t r)
{
    switch (r)
    {
        case STBL_ACK:     return "ACK";
        case STBL_NACK:    return "NACK";
        case STBL_TIMEOUT: return "timeout";
        default:           return "error";
    }
}

stbl_result_t stbl_sync(UART_HandleTypeDef *huart)
{
    uint8_t tx = STBL_BYTE_INIT;
    HAL_StatusTypeDef st;

    stbl_flush_rx(huart);

    /* Send 0x7F exactly once. */
    st = HAL_UART_Transmit(huart, &tx, 1, STBL_TX_TIMEOUT_MS);
    if (st != HAL_OK)
    {
        return STBL_ERR;
    }

    /* Read one reply byte and classify it. */
    return stbl_read_ack(huart);
}

stbl_result_t stbl_send_cmd(UART_HandleTypeDef *huart, uint8_t cmd)
{
    uint8_t tx[2] = { cmd, (uint8_t)(0xFFU ^ cmd) };
    HAL_StatusTypeDef st;

    stbl_flush_rx(huart);

    /* AN3155: command byte followed by its XOR-complement. */
    st = HAL_UART_Transmit(huart, tx, 2, STBL_TX_TIMEOUT_MS);
    if (st != HAL_OK)
    {
        return STBL_ERR;
    }

    return stbl_read_ack(huart);
}

stbl_result_t stbl_get_id(UART_HandleTypeDef *huart, uint16_t *pPid)
{
    stbl_result_t r;
    uint8_t n = 0;
    uint16_t pid = 0;

    if (pPid != NULL)
    {
        *pPid = 0;
    }

    r = stbl_send_cmd(huart, STBL_CMD_GET_ID);
    if (r != STBL_ACK)
    {
        return r;
    }

    /* N = (number of PID bytes - 1); for STM32 this is 0x01 (2-byte PID). */
    r = stbl_read_data(huart, &n);
    if (r != STBL_ACK)
    {
        return r;
    }

    /* Read N+1 PID bytes, MSB first. */
    for (uint16_t i = 0; i < (uint16_t)n + 1U; i++)
    {
        uint8_t b = 0;
        r = stbl_read_data(huart, &b);
        if (r != STBL_ACK)
        {
            return r;
        }
        pid = (uint16_t)((pid << 8) | b);
    }

    /* Trailing ACK closes the command. */
    r = stbl_read_ack(huart);
    if (r != STBL_ACK)
    {
        return r;
    }

    if (pPid != NULL)
    {
        *pPid = (uint16_t)(pid & 0x0FFFU);   /* 12-bit PID */
    }
    return STBL_ACK;
}

stbl_result_t stbl_get(UART_HandleTypeDef *huart, uint8_t *pVersion, uint8_t *pExtendedErase)
{
    stbl_result_t r;
    uint8_t n = 0;
    uint8_t version = 0;
    uint8_t ext_erase = 0;

    if (pVersion != NULL)
    {
        *pVersion = 0;
    }
    if (pExtendedErase != NULL)
    {
        *pExtendedErase = 0;
    }

    r = stbl_send_cmd(huart, STBL_CMD_GET);
    if (r != STBL_ACK)
    {
        return r;
    }

    /* N = (number of bytes that follow the version, i.e. supported commands). */
    r = stbl_read_data(huart, &n);
    if (r != STBL_ACK)
    {
        return r;
    }

    /* Exactly N+1 bytes sit between the two ACKs: [version][N command bytes]. */
    for (uint16_t i = 0; i < (uint16_t)n + 1U; i++)
    {
        uint8_t b = 0;
        r = stbl_read_data(huart, &b);
        if (r != STBL_ACK)
        {
            return r;
        }

        if (i == 0)
        {
            version = b;                       /* first byte after N is the version */
        }
        else if (b == STBL_CMD_ERASE_EXT)      /* 0x44 present -> extended erase */
        {
            ext_erase = 1;
        }
    }

    /* Trailing ACK. */
    r = stbl_read_ack(huart);
    if (r != STBL_ACK)
    {
        return r;
    }

    if (pVersion != NULL)
    {
        *pVersion = version;
    }
    if (pExtendedErase != NULL)
    {
        *pExtendedErase = ext_erase;
    }
    return STBL_ACK;
}

stbl_result_t stbl_mass_erase(UART_HandleTypeDef *huart)
{
    /* 0x44 / 0xBB command pair. */
    uint8_t cmd[2]   = { STBL_CMD_ERASE_EXT, (uint8_t)(0xFFU ^ STBL_CMD_ERASE_EXT) };
    /* Global mass-erase special code 0xFFFF, then its checksum (0xFF ^ 0xFF). */
    uint8_t erase[3] = { 0xFF, 0xFF, 0x00 };
    stbl_result_t r;

    stbl_flush_rx(huart);

    if (HAL_UART_Transmit(huart, cmd, 2, STBL_TX_TIMEOUT_MS) != HAL_OK)
    {
        return STBL_ERR;
    }
    r = stbl_read_ack(huart);
    if (r != STBL_ACK)
    {
        return r;
    }

    if (HAL_UART_Transmit(huart, erase, 3, STBL_TX_TIMEOUT_MS) != HAL_OK)
    {
        return STBL_ERR;
    }
    /* The second ACK only comes after the flash erase finishes — allow seconds. */
    return stbl_read_ack_to(huart, STBL_ERASE_TIMEOUT_MS);
}

stbl_result_t stbl_read_memory(UART_HandleTypeDef *huart, uint32_t addr, uint8_t *buf, uint8_t len)
{
    uint8_t aframe[5];   /* address MSB-first + XOR checksum */
    uint8_t nframe[2];   /* (len-1) + its complement */
    stbl_result_t r;

    if (buf == NULL || len == 0U || len > 128U)
    {
        return STBL_ERR;
    }

    /* Command 0x11 / 0xEE. */
    r = stbl_send_cmd(huart, STBL_CMD_READ_MEM);
    if (r != STBL_ACK)
    {
        return r;
    }

    /* Address, MSB first, followed by the XOR of the 4 address bytes. */
    aframe[0] = (uint8_t)(addr >> 24);
    aframe[1] = (uint8_t)(addr >> 16);
    aframe[2] = (uint8_t)(addr >> 8);
    aframe[3] = (uint8_t)(addr);
    aframe[4] = stbl_xor(aframe, 4);
    if (HAL_UART_Transmit(huart, aframe, 5, STBL_TX_TIMEOUT_MS) != HAL_OK)
    {
        return STBL_ERR;
    }
    r = stbl_read_ack(huart);
    if (r != STBL_ACK)
    {
        return r;
    }

    /* Number of bytes to read: (len-1) and its complement. */
    nframe[0] = (uint8_t)(len - 1U);
    nframe[1] = (uint8_t)((len - 1U) ^ 0xFFU);
    if (HAL_UART_Transmit(huart, nframe, 2, STBL_TX_TIMEOUT_MS) != HAL_OK)
    {
        return STBL_ERR;
    }

    /* Bootloader ACKs the length, then streams len data bytes. */
    r = stbl_read_ack(huart);
    if (r != STBL_ACK)
    {
        return r;
    }
    for (uint8_t i = 0; i < len; i++)
    {
        r = stbl_read_data(huart, &buf[i]);
        if (r != STBL_ACK)
        {
            return r;
        }
    }

    return STBL_ACK;
}

stbl_result_t stbl_write_memory(UART_HandleTypeDef *huart, uint32_t addr, const uint8_t *data, uint8_t len)
{
    uint8_t aframe[5];          /* address MSB-first + XOR checksum */
    uint8_t packet[1 + 128 + 1]; /* (len-1) + up to 128 data bytes + checksum */
    stbl_result_t r;

    if (data == NULL || len == 0U || len > 128U || (len % 4U) != 0U)
    {
        return STBL_ERR;
    }

    /* Command 0x31 / 0xCE. */
    r = stbl_send_cmd(huart, STBL_CMD_WRITE_MEM);
    if (r != STBL_ACK)
    {
        return r;
    }

    /* Address, MSB first, + XOR checksum. */
    aframe[0] = (uint8_t)(addr >> 24);
    aframe[1] = (uint8_t)(addr >> 16);
    aframe[2] = (uint8_t)(addr >> 8);
    aframe[3] = (uint8_t)(addr);
    aframe[4] = stbl_xor(aframe, 4);
    if (HAL_UART_Transmit(huart, aframe, 5, STBL_TX_TIMEOUT_MS) != HAL_OK)
    {
        return STBL_ERR;
    }
    r = stbl_read_ack(huart);
    if (r != STBL_ACK)
    {
        return r;
    }

    /* Data packet: N=(len-1), the len data bytes, then checksum = XOR of all of
     * those (the N byte together with every data byte). */
    packet[0] = (uint8_t)(len - 1U);
    for (uint8_t i = 0; i < len; i++)
    {
        packet[1 + i] = data[i];
    }
    packet[1 + len] = stbl_xor(packet, (uint16_t)(1U + len));

    if (HAL_UART_Transmit(huart, packet, (uint16_t)(len + 2U), STBL_TX_TIMEOUT_MS) != HAL_OK)
    {
        return STBL_ERR;
    }

    /* ACK after the page has been programmed. */
    return stbl_read_ack(huart);
}

stbl_result_t stbl_go(UART_HandleTypeDef *huart, uint32_t address)
{
    uint8_t aframe[5];   /* address MSB-first + XOR checksum */
    stbl_result_t r;

    /* Command 0x21 / 0xDE. */
    r = stbl_send_cmd(huart, STBL_CMD_GO);
    if (r != STBL_ACK)
    {
        return r;
    }

    /* Jump address, MSB first, + XOR checksum. */
    aframe[0] = (uint8_t)(address >> 24);
    aframe[1] = (uint8_t)(address >> 16);
    aframe[2] = (uint8_t)(address >> 8);
    aframe[3] = (uint8_t)(address);
    aframe[4] = stbl_xor(aframe, 4);
    if (HAL_UART_Transmit(huart, aframe, 5, STBL_TX_TIMEOUT_MS) != HAL_OK)
    {
        return STBL_ERR;
    }

    return stbl_read_ack(huart);
}

stbl_prog_result_t stbl_program_image(UART_HandleTypeDef *huart, uint32_t base,
                                      const uint8_t *data, uint32_t len)
{
    stbl_prog_result_t res = { STBL_ERR, 0, 0, 0 };
    uint32_t off;

    if (data == NULL || len == 0U)
    {
        res.status = STBL_ERR;
        return res;
    }

    /* --- Mass-erase the whole user flash first. --- */
    res.status = stbl_mass_erase(huart);
    if (res.status != STBL_ACK)
    {
        return res;
    }
    res.erase_ok = 1;

    /* --- Write the image in <=128-byte chunks, incrementing the address. --- */
    for (off = 0; off < len; )
    {
        uint8_t chunk[128];
        uint32_t remaining = len - off;
        uint32_t n = (remaining > 128U) ? 128U : remaining;
        uint32_t wlen = n;

        for (uint32_t i = 0; i < n; i++)
        {
            chunk[i] = data[off + i];
        }
        /* Write Memory needs a length that is a multiple of 4; pad a final short
           chunk up with 0xFF (the erased-flash value). n<=128 and padding adds
           at most 3, so wlen never exceeds 128. */
        while ((wlen % 4U) != 0U)
        {
            chunk[wlen] = 0xFF;
            wlen++;
        }

        res.status = stbl_write_memory(huart, base + off, chunk, (uint8_t)wlen);
        if (res.status != STBL_ACK)
        {
            return res;
        }
        off += n;
    }
    res.write_ok = 1;

    /* --- Read the whole image back in <=128-byte chunks and compare to data.
           Only the actual image bytes are compared (not any 0xFF write-padding). */
    res.verified = 1;
    for (off = 0; off < len; )
    {
        uint8_t rb[128];
        uint32_t remaining = len - off;
        uint32_t n = (remaining > 128U) ? 128U : remaining;

        res.status = stbl_read_memory(huart, base + off, rb, (uint8_t)n);
        if (res.status != STBL_ACK)
        {
            res.verified = 0;
            return res;
        }
        for (uint32_t i = 0; i < n; i++)
        {
            if (rb[i] != data[off + i])
            {
                res.verified = 0;
            }
        }
        off += n;
    }

    return res;   /* status == STBL_ACK; .verified reflects the comparison */
}
