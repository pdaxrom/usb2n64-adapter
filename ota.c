#include "ota.h"

#include <string.h>

#ifndef OTA_HOST_TEST
#include "pico/platform.h"
#include "hardware/flash.h"
#define OTA_RAM_FUNC(x) __not_in_flash_func(x)
#else
#define OTA_RAM_FUNC(x) x
#endif

static const ota_hal_t *s_hal = NULL;

static uint8_t s_sector_buf[FLASH_SECTOR_SIZE] __attribute__((aligned(4)));

static volatile ota_state_t  s_state = OTA_STATE_IDLE;
static volatile ota_status_t s_last_error = OTA_OK;

static volatile uint32_t s_image_size = 0;
static volatile uint32_t s_expected_crc32 = 0;
static volatile uint16_t s_total_blocks = 0;
static volatile uint16_t s_next_block = 0;

static volatile uint32_t s_sector_offset = 0;
static volatile uint32_t s_sector_fill = 0;
static volatile uint32_t s_pending_flush_offset = 0;

static volatile bool s_image_valid = false;
static volatile bool s_pending_flush = false;
static volatile bool s_pending_commit = false;
static volatile bool s_pending_bootsel = false;

static inline uint16_t OTA_RAM_FUNC(be16_get)(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static inline void OTA_RAM_FUNC(be16_put)(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFu);
}

static inline uint32_t OTA_RAM_FUNC(be32_get)(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) |
           ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  |
           ((uint32_t)p[3]);
}

static inline void OTA_RAM_FUNC(be32_put)(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v & 0xFFu);
}

static inline uint32_t le32_get(const uint8_t *p)
{
    return ((uint32_t)p[0])       |
           ((uint32_t)p[1] << 8)  |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline uint8_t OTA_RAM_FUNC(make_ack)(uint8_t *rx, ota_status_t status)
{
    rx[0] = (uint8_t)status;
    rx[1] = ota_crc8(rx, 1);
    return 2u;
}

uint8_t OTA_RAM_FUNC(ota_crc8)(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00u;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8u; b++) {
            if (crc & 0x80u) {
                crc = (uint8_t)((crc << 1) ^ 0x07u);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint32_t ota_crc32_update(uint32_t crc, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (uint8_t b = 0; b < 8u; b++) {
            if (crc & 1u) {
                crc = (crc >> 1) ^ 0xEDB88320u;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

uint32_t ota_crc32(const uint8_t *data, size_t len)
{
    return ota_crc32_update(0xFFFFFFFFu, data, len) ^ 0xFFFFFFFFu;
}

uint32_t ota_boot2_crc32(const uint8_t *boot2_252)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < 252u; i++) {
        crc ^= ((uint32_t)boot2_252[i] << 24);
        for (uint8_t b = 0; b < 8u; b++) {
            if (crc & 0x80000000u) {
                crc = (crc << 1) ^ 0x04C11DB7u;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

ota_status_t ota_validate_image(const uint8_t *image, uint32_t size, uint32_t expected_crc32)
{
    if (image == NULL || size < OTA_MIN_IMAGE_SIZE || size > OTA_MAX_IMAGE_SIZE) {
        return OTA_ERR_SIZE;
    }

    uint32_t const stored_boot2_crc = le32_get(image + 252u);
    if (ota_boot2_crc32(image) != stored_boot2_crc) {
        return OTA_ERR_BAD_BOOT2;
    }

    uint32_t const sp = le32_get(image + 0x100u);
    uint32_t const reset = le32_get(image + 0x104u);

    bool const sp_ok = ((sp & 3u) == 0u) && (sp >= 0x20000400u) && (sp <= 0x20042000u);
    bool const reset_thumb = (reset & 1u) == 1u;
    bool const reset_flash = (reset >= 0x10000100u) && (reset < (0x10000000u + OTA_MAX_IMAGE_SIZE));
    bool const reset_ram   = (reset >= 0x20000000u) && (reset < 0x20042000u);

    if (!sp_ok || !reset_thumb || !(reset_flash || reset_ram)) {
        return OTA_ERR_BAD_VECTOR;
    }

    if (ota_crc32(image, size) != expected_crc32) {
        return OTA_ERR_VERIFY_CRC;
    }

    return OTA_OK;
}

void ota_init(const ota_hal_t *hal)
{
    s_hal = hal;
    s_state = OTA_STATE_IDLE;
    s_last_error = OTA_OK;
    s_image_size = 0;
    s_expected_crc32 = 0;
    s_total_blocks = 0;
    s_next_block = 0;
    s_sector_offset = 0;
    s_sector_fill = 0;
    s_pending_flush_offset = 0;
    s_image_valid = false;
    s_pending_flush = false;
    s_pending_commit = false;
    s_pending_bootsel = false;
    memset(s_sector_buf, 0xFF, sizeof(s_sector_buf));
}

uint8_t OTA_RAM_FUNC(ota_cmd_extra_tx_bytes)(uint8_t cmd)
{
    switch (cmd) {
    case OTA_CMD_BEGIN:   return 13u; /* 4 magic + 4 size + 4 crc32 + 1 crc8 */
    case OTA_CMD_WRITE:   return 35u; /* 2 seq + 32 data + 1 crc8 */
    case OTA_CMD_COMMIT:  return 9u;  /* 4 magic + 4 crc32 + 1 crc8 */
    case OTA_CMD_BOOTSEL: return 5u;  /* 4 magic + 1 crc8 */
    default:              return 0u;
    }
}

uint8_t OTA_RAM_FUNC(ota_handle_command)(const uint8_t *tx, uint8_t tx_len, uint8_t *rx)
{
    if (tx == NULL || rx == NULL || tx_len == 0u) {
        return 0u;
    }

    uint8_t const cmd = tx[0];

    switch (cmd) {
    case OTA_CMD_GET_INFO: {
        uint8_t flags = OTA_FLAG_OTA_SUPPORTED | OTA_FLAG_BOOTSEL_SUPP;
        if (s_hal != NULL && s_hal->is_mempack_dirty != NULL && s_hal->is_mempack_dirty()) {
            flags |= OTA_FLAG_MEMPACK_DIRTY;
        }
        if (FW_GIT_DIRTY) {
            flags |= OTA_FLAG_GIT_DIRTY;
        }
        rx[0] = 'U';
        rx[1] = '2';
        rx[2] = 'N';
        rx[3] = '6';
        rx[4] = '4';
        rx[5] = OTA_PROTOCOL_VERSION;
        rx[6] = FW_VERSION_MAJOR;
        rx[7] = FW_VERSION_MINOR;
        rx[8] = FW_VERSION_PATCH;
        be32_put(&rx[9], (uint32_t)FW_GIT_HASH);
        rx[13] = (uint8_t)s_state;
        be16_put(&rx[14], (uint16_t)(OTA_MAX_IMAGE_SIZE / 1024u));
        be16_put(&rx[16], (uint16_t)OTA_CHUNK_SIZE);
        rx[18] = flags;
        rx[19] = ota_crc8(rx, 19u);
        return 20u;
    }

    case OTA_CMD_BEGIN: {
        if (s_state == OTA_STATE_BUSY_FLUSH || s_state == OTA_STATE_BUSY_COMMIT) {
            return make_ack(rx, OTA_ERR_BUSY);
        }
        if (tx_len != 14u || ota_crc8(tx, 13u) != tx[13]) {
            s_last_error = OTA_ERR_CRC;
            return make_ack(rx, OTA_ERR_CRC);
        }
        if (be32_get(&tx[1]) != OTA_MAGIC) {
            s_last_error = OTA_ERR_MAGIC;
            return make_ack(rx, OTA_ERR_MAGIC);
        }
        uint32_t const img_size = be32_get(&tx[5]);
        if (img_size < OTA_MIN_IMAGE_SIZE || img_size > OTA_MAX_IMAGE_SIZE) {
            s_last_error = OTA_ERR_SIZE;
            return make_ack(rx, OTA_ERR_SIZE);
        }

        s_image_size = img_size;
        s_expected_crc32 = be32_get(&tx[9]);
        s_total_blocks = (uint16_t)((img_size + OTA_CHUNK_SIZE - 1u) / OTA_CHUNK_SIZE);
        s_next_block = 0u;
        s_sector_offset = 0u;
        s_sector_fill = 0u;
        s_pending_flush_offset = 0u;
        s_image_valid = false;
        s_pending_flush = false;
        s_pending_commit = false;
        s_last_error = OTA_OK;
        memset(s_sector_buf, 0xFF, sizeof(s_sector_buf));
        s_state = OTA_STATE_RECEIVING;
        return make_ack(rx, OTA_OK);
    }

    case OTA_CMD_WRITE: {
        if (s_state == OTA_STATE_BUSY_FLUSH || s_state == OTA_STATE_BUSY_COMMIT) {
            return make_ack(rx, OTA_ERR_BUSY);
        }
        if (s_state != OTA_STATE_RECEIVING) {
            return make_ack(rx, OTA_ERR_STATE);
        }
        if (tx_len != 36u || ota_crc8(tx, 35u) != tx[35]) {
            s_last_error = OTA_ERR_CRC;
            return make_ack(rx, OTA_ERR_CRC);
        }

        uint16_t const block_idx = be16_get(&tx[1]);

        /* Idempotent handling for retried previous block */
        if (s_next_block > 0u && block_idx == (uint16_t)(s_next_block - 1u)) {
            return make_ack(rx, OTA_OK);
        }

        if (block_idx != s_next_block || block_idx >= s_total_blocks) {
            s_last_error = OTA_ERR_SEQ;
            return make_ack(rx, OTA_ERR_SEQ);
        }

        uint32_t const written = (uint32_t)block_idx * OTA_CHUNK_SIZE;
        uint32_t const remaining = s_image_size - written;
        uint32_t const valid_bytes = (remaining < OTA_CHUNK_SIZE) ? remaining : OTA_CHUNK_SIZE;

        memcpy(&s_sector_buf[s_sector_fill], &tx[3], valid_bytes);
        if (valid_bytes < OTA_CHUNK_SIZE) {
            memset(&s_sector_buf[s_sector_fill + valid_bytes], 0xFF, OTA_CHUNK_SIZE - valid_bytes);
        }

        s_sector_fill += OTA_CHUNK_SIZE;
        s_next_block++;
        s_last_error = OTA_OK;

        if (s_sector_fill == FLASH_SECTOR_SIZE || s_next_block == s_total_blocks) {
            if (s_sector_fill < FLASH_SECTOR_SIZE) {
                memset(&s_sector_buf[s_sector_fill], 0xFF, FLASH_SECTOR_SIZE - s_sector_fill);
            }
            s_pending_flush_offset = s_sector_offset;
            s_pending_flush = true;
            s_state = OTA_STATE_BUSY_FLUSH;
        }

        return make_ack(rx, OTA_OK);
    }

    case OTA_CMD_STATUS: {
        uint16_t const next_blk = s_next_block;
        uint16_t const total_blk = s_total_blocks;
        rx[0] = (uint8_t)s_state;
        rx[1] = (uint8_t)s_last_error;
        be16_put(&rx[2], next_blk);
        rx[4] = (total_blk > 0u) ? (uint8_t)(((uint32_t)next_blk * 100u) / total_blk) : 0u;
        rx[5] = ota_crc8(rx, 5u);
        return 6u;
    }

    case OTA_CMD_COMMIT: {
        if (s_state == OTA_STATE_BUSY_FLUSH || s_state == OTA_STATE_BUSY_COMMIT) {
            return make_ack(rx, OTA_ERR_BUSY);
        }
        if (tx_len != 10u || ota_crc8(tx, 9u) != tx[9]) {
            s_last_error = OTA_ERR_CRC;
            return make_ack(rx, OTA_ERR_CRC);
        }
        if (be32_get(&tx[1]) != OTA_MAGIC) {
            s_last_error = OTA_ERR_MAGIC;
            return make_ack(rx, OTA_ERR_MAGIC);
        }
        if (s_state != OTA_STATE_READY_COMMIT || !s_image_valid) {
            s_last_error = OTA_ERR_STATE;
            return make_ack(rx, OTA_ERR_STATE);
        }
        if (be32_get(&tx[5]) != s_expected_crc32) {
            s_last_error = OTA_ERR_VERIFY_CRC;
            return make_ack(rx, OTA_ERR_VERIFY_CRC);
        }

        s_pending_commit = true;
        s_state = OTA_STATE_BUSY_COMMIT;
        s_last_error = OTA_OK;
        return make_ack(rx, OTA_OK);
    }

    case OTA_CMD_BOOTSEL: {
        if (s_state == OTA_STATE_BUSY_FLUSH || s_state == OTA_STATE_BUSY_COMMIT) {
            return make_ack(rx, OTA_ERR_BUSY);
        }
        if (tx_len != 6u || ota_crc8(tx, 5u) != tx[5]) {
            s_last_error = OTA_ERR_CRC;
            return make_ack(rx, OTA_ERR_CRC);
        }
        if (be32_get(&tx[1]) != OTA_MAGIC) {
            s_last_error = OTA_ERR_MAGIC;
            return make_ack(rx, OTA_ERR_MAGIC);
        }

        s_pending_bootsel = true;
        return make_ack(rx, OTA_OK);
    }

    default:
        return 0u;
    }
}

bool OTA_RAM_FUNC(ota_is_active)(void)
{
    return (s_state != OTA_STATE_IDLE) || s_pending_flush || s_pending_commit || s_pending_bootsel;
}

void OTA_RAM_FUNC(ota_poll)(void)
{
    if (s_hal == NULL) {
        return;
    }

    if (s_pending_flush) {
        uint32_t const target = OTA_STAGING_OFFSET + s_pending_flush_offset;

        s_hal->lock_begin();
        s_hal->flash_erase_sector(target);
        s_hal->flash_program_sector(target, s_sector_buf);
        s_hal->lock_end();

        s_sector_offset += FLASH_SECTOR_SIZE;
        s_sector_fill = 0u;
        memset(s_sector_buf, 0xFF, sizeof(s_sector_buf));
        s_pending_flush = false;

        if (s_next_block < s_total_blocks) {
            s_state = OTA_STATE_RECEIVING;
        } else {
            const uint8_t *staged = s_hal->flash_read_ptr(OTA_STAGING_OFFSET);
            ota_status_t const st = ota_validate_image(staged, s_image_size, s_expected_crc32);
            if (st == OTA_OK) {
                s_image_valid = true;
                s_last_error = OTA_OK;
                s_state = OTA_STATE_READY_COMMIT;
            } else {
                s_image_valid = false;
                s_last_error = st;
                s_state = OTA_STATE_ERROR;
            }
        }
        return;
    }

    if (s_pending_commit) {
        s_pending_commit = false;

        const uint8_t *staged = s_hal->flash_read_ptr(OTA_STAGING_OFFSET);
        ota_status_t const st = ota_validate_image(staged, s_image_size, s_expected_crc32);
        if (st != OTA_OK) {
            s_image_valid = false;
            s_last_error = st;
            s_state = OTA_STATE_ERROR;
            return;
        }

        if (s_hal->pre_reboot_hook != NULL) {
            s_hal->pre_reboot_hook();
        }

        uint32_t const aligned_size = (s_image_size + FLASH_SECTOR_SIZE - 1u) & ~(FLASH_SECTOR_SIZE - 1u);

        s_hal->lock_begin();
        for (uint32_t off = 0u; off < aligned_size; off += FLASH_SECTOR_SIZE) {
            memcpy(s_sector_buf, s_hal->flash_read_ptr(OTA_STAGING_OFFSET + off), FLASH_SECTOR_SIZE);
            s_hal->flash_erase_sector(OTA_ACTIVE_OFFSET + off);
            s_hal->flash_program_sector(OTA_ACTIVE_OFFSET + off, s_sector_buf);
        }

        if (memcmp(s_hal->flash_read_ptr(OTA_ACTIVE_OFFSET),
                   s_hal->flash_read_ptr(OTA_STAGING_OFFSET),
                   s_image_size) == 0) {
            s_hal->reboot_app();
        } else {
            s_hal->lock_end();
            s_last_error = OTA_ERR_FLASH;
            s_state = OTA_STATE_ERROR;
        }
        return;
    }

    if (s_pending_bootsel) {
        s_pending_bootsel = false;

        if (s_hal->pre_reboot_hook != NULL) {
            s_hal->pre_reboot_hook();
        }
        s_hal->lock_begin();
        s_hal->reboot_bootsel();
    }
}
