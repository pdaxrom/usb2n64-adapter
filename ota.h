#ifndef _OTA_H_
#define _OTA_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef OTA_HOST_TEST
#include "hardware/flash.h"
#endif

#define FW_VERSION_MAJOR        1
#define FW_VERSION_MINOR        1
#define FW_VERSION_PATCH        0

#if defined(__has_include)
#if __has_include("git_version.h")
#include "git_version.h"
#endif
#endif

#ifndef FW_GIT_HASH
#define FW_GIT_HASH             0x00000000u
#endif

#ifndef FW_GIT_DIRTY
#define FW_GIT_DIRTY            0
#endif

#define OTA_PROTOCOL_VERSION    1
#define OTA_MAGIC               0x55324E36u /* "U2N6" */

#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES   (2u * 1024u * 1024u)
#endif

#ifndef FLASH_SECTOR_SIZE
#define FLASH_SECTOR_SIZE       4096u
#endif

#define OTA_ACTIVE_OFFSET       0x000000u
#define OTA_STAGING_OFFSET      0x080000u
#define OTA_MAX_IMAGE_SIZE      (512u * 1024u)
#define OTA_MIN_IMAGE_SIZE      512u
#define OTA_CHUNK_SIZE          32u
#define OTA_MAX_TX_LEN          36u
#define OTA_MAX_RX_LEN          20u

/* Joybus OTA command opcodes */
#define OTA_CMD_GET_INFO        0xE0u /* TX 1,  RX 20 */
#define OTA_CMD_BEGIN           0xE1u /* TX 14, RX 2  */
#define OTA_CMD_WRITE           0xE2u /* TX 36, RX 2  */
#define OTA_CMD_STATUS          0xE3u /* TX 1,  RX 6  */
#define OTA_CMD_COMMIT          0xE4u /* TX 10, RX 2  */
#define OTA_CMD_BOOTSEL         0xE5u /* TX 6,  RX 2  */

/* GET_INFO flags byte */
#define OTA_FLAG_OTA_SUPPORTED  0x01u
#define OTA_FLAG_BOOTSEL_SUPP   0x02u
#define OTA_FLAG_MEMPACK_DIRTY  0x04u
#define OTA_FLAG_GIT_DIRTY      0x08u

typedef enum {
    OTA_STATE_IDLE         = 0,
    OTA_STATE_RECEIVING    = 1,
    OTA_STATE_BUSY_FLUSH   = 2,
    OTA_STATE_READY_COMMIT = 3,
    OTA_STATE_BUSY_COMMIT  = 4,
    OTA_STATE_ERROR        = 5,
} ota_state_t;

typedef enum {
    OTA_OK             = 0x00,
    OTA_ERR_BUSY       = 0x01,
    OTA_ERR_CRC        = 0x02,
    OTA_ERR_MAGIC      = 0x03,
    OTA_ERR_SIZE       = 0x04,
    OTA_ERR_STATE      = 0x05,
    OTA_ERR_SEQ        = 0x06,
    OTA_ERR_VERIFY_CRC = 0x07,
    OTA_ERR_BAD_BOOT2  = 0x08,
    OTA_ERR_BAD_VECTOR = 0x09,
    OTA_ERR_FLASH      = 0x0A,
} ota_status_t;

typedef struct {
    const uint8_t *(*flash_read_ptr)(uint32_t flash_offset);
    void (*flash_erase_sector)(uint32_t flash_offset);
    void (*flash_program_sector)(uint32_t flash_offset, const uint8_t *ram_buf);
    void (*lock_begin)(void);
    void (*lock_end)(void);
    void (*pre_reboot_hook)(void);
    void (*reboot_app)(void);
    void (*reboot_bootsel)(void);
    bool (*is_mempack_dirty)(void);
} ota_hal_t;

void ota_init(const ota_hal_t *hal);

uint8_t  ota_crc8(const uint8_t *data, size_t len);
uint32_t ota_crc32_update(uint32_t crc, const uint8_t *data, size_t len);
uint32_t ota_crc32(const uint8_t *data, size_t len);
uint32_t ota_boot2_crc32(const uint8_t *boot2_252);

ota_status_t ota_validate_image(const uint8_t *image, uint32_t size, uint32_t expected_crc32);

uint8_t ota_cmd_extra_tx_bytes(uint8_t cmd);
uint8_t ota_handle_command(const uint8_t *tx, uint8_t tx_len, uint8_t *rx);
bool    ota_is_active(void);
void    ota_poll(void);

#endif /* _OTA_H_ */
