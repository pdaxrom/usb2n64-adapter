#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ota.h"

#define MEMPACK_OFFSET (PICO_FLASH_SIZE_BYTES - (32u * 1024u))

static uint8_t sim_flash[PICO_FLASH_SIZE_BYTES];
static int s_lock_depth = 0;
static int s_reboot_app_count = 0;
static int s_reboot_bootsel_count = 0;
static int s_pre_reboot_count = 0;
static bool s_mempack_dirty = false;

static const uint8_t *sim_read_ptr(uint32_t offset)
{
    assert(offset < PICO_FLASH_SIZE_BYTES);
    return &sim_flash[offset];
}

static void sim_erase_sector(uint32_t offset)
{
    assert(s_lock_depth == 1);
    assert((offset % FLASH_SECTOR_SIZE) == 0u);
    assert(offset + FLASH_SECTOR_SIZE <= PICO_FLASH_SIZE_BYTES);
    memset(&sim_flash[offset], 0xFF, FLASH_SECTOR_SIZE);
}

static void sim_program_sector(uint32_t offset, const uint8_t *ram_buf)
{
    assert(s_lock_depth == 1);
    assert((offset % FLASH_SECTOR_SIZE) == 0u);
    assert(offset + FLASH_SECTOR_SIZE <= PICO_FLASH_SIZE_BYTES);
    /* Ensure caller passes a RAM pointer, never a flash/XIP pointer */
    assert(ram_buf < sim_flash || ram_buf >= sim_flash + PICO_FLASH_SIZE_BYTES);
    for (size_t i = 0; i < FLASH_SECTOR_SIZE; i++) {
        /* RP2040 NOR flash can only clear 1 -> 0 bits */
        assert((sim_flash[offset + i] & ram_buf[i]) == ram_buf[i]);
        sim_flash[offset + i] = ram_buf[i];
    }
}

static void sim_lock_begin(void)
{
    assert(s_lock_depth == 0);
    s_lock_depth++;
}

static void sim_lock_end(void)
{
    assert(s_lock_depth == 1);
    s_lock_depth--;
}

static void sim_pre_reboot(void)
{
    s_pre_reboot_count++;
}

static void sim_reboot_app(void)
{
    s_reboot_app_count++;
}

static void sim_reboot_bootsel(void)
{
    s_reboot_bootsel_count++;
}

static bool sim_is_mempack_dirty(void)
{
    return s_mempack_dirty;
}

static const ota_hal_t sim_hal = {
    .flash_read_ptr       = sim_read_ptr,
    .flash_erase_sector   = sim_erase_sector,
    .flash_program_sector = sim_program_sector,
    .lock_begin           = sim_lock_begin,
    .lock_end             = sim_lock_end,
    .pre_reboot_hook      = sim_pre_reboot,
    .reboot_app           = sim_reboot_app,
    .reboot_bootsel       = sim_reboot_bootsel,
    .is_mempack_dirty     = sim_is_mempack_dirty,
};

static void reset_sim(void)
{
    memset(sim_flash, 0xFF, sizeof(sim_flash));
    /* Seed memory pak area with known pattern */
    for (uint32_t i = 0; i < 32u * 1024u; i++) {
        sim_flash[MEMPACK_OFFSET + i] = (uint8_t)(0xA5u ^ (i & 0xFFu));
    }
    s_lock_depth = 0;
    s_reboot_app_count = 0;
    s_reboot_bootsel_count = 0;
    s_pre_reboot_count = 0;
    s_mempack_dirty = false;
    ota_init(&sim_hal);
}

static void verify_mempack_intact(void)
{
    for (uint32_t i = 0; i < 32u * 1024u; i++) {
        assert(sim_flash[MEMPACK_OFFSET + i] == (uint8_t)(0xA5u ^ (i & 0xFFu)));
    }
}

static void put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFu);
}

static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v & 0xFFu);
}

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static uint8_t send_cmd(const uint8_t *tx, uint8_t tx_len, uint8_t *rx)
{
    uint8_t rx_len = ota_handle_command(tx, tx_len, rx);
    assert(rx_len >= 2u);
    assert(ota_crc8(rx, (size_t)(rx_len - 1u)) == rx[rx_len - 1u]);
    return rx_len;
}

static void build_begin(uint8_t tx[14], uint32_t magic, uint32_t size, uint32_t crc)
{
    tx[0] = OTA_CMD_BEGIN;
    put_be32(&tx[1], magic);
    put_be32(&tx[5], size);
    put_be32(&tx[9], crc);
    tx[13] = ota_crc8(tx, 13u);
}

static void build_write(uint8_t tx[36], uint16_t seq, const uint8_t *data, size_t n)
{
    tx[0] = OTA_CMD_WRITE;
    put_be16(&tx[1], seq);
    memset(&tx[3], 0xFF, 32u);
    memcpy(&tx[3], data, n);
    tx[35] = ota_crc8(tx, 35u);
}

static void build_commit(uint8_t tx[10], uint32_t magic, uint32_t crc)
{
    tx[0] = OTA_CMD_COMMIT;
    put_be32(&tx[1], magic);
    put_be32(&tx[5], crc);
    tx[9] = ota_crc8(tx, 9u);
}

static void build_bootsel(uint8_t tx[6], uint32_t magic)
{
    tx[0] = OTA_CMD_BOOTSEL;
    put_be32(&tx[1], magic);
    tx[5] = ota_crc8(tx, 5u);
}

static void make_synthetic_image(uint8_t *img, uint32_t size)
{
    for (uint32_t i = 0; i < size; i++) {
        img[i] = (uint8_t)((i * 37u + 13u) & 0xFFu);
    }
    /* Valid RP2040 boot2 CRC32 */
    put_le32(img + 252u, ota_boot2_crc32(img));
    /* Valid Cortex-M0+ vector table at 0x100 */
    put_le32(img + 0x100u, 0x20042000u); /* SP */
    put_le32(img + 0x104u, 0x100001F7u); /* Thumb Reset Handler */
}

static void stream_full_image(const uint8_t *img, uint32_t size, bool test_retry)
{
    uint32_t const img_crc = ota_crc32(img, size);
    uint16_t const total_blocks = (uint16_t)((size + OTA_CHUNK_SIZE - 1u) / OTA_CHUNK_SIZE);
    uint8_t tx[36], rx[OTA_MAX_RX_LEN];

    build_begin(tx, OTA_MAGIC, size, img_crc);
    assert(send_cmd(tx, 14u, rx) == 2u && rx[0] == OTA_OK);
    assert(ota_is_active());

    for (uint16_t blk = 0; blk < total_blocks; blk++) {
        uint32_t off = (uint32_t)blk * OTA_CHUNK_SIZE;
        uint32_t n = (size - off < OTA_CHUNK_SIZE) ? (size - off) : OTA_CHUNK_SIZE;
        build_write(tx, blk, img + off, n);
        assert(send_cmd(tx, 36u, rx) == 2u && rx[0] == OTA_OK);

        /* Test idempotent duplicate retry of previous non-flush block */
        if (test_retry && blk == 5u) {
            assert(send_cmd(tx, 36u, rx) == 2u && rx[0] == OTA_OK);
        }

        uint8_t st_tx[1] = { OTA_CMD_STATUS };
        assert(send_cmd(st_tx, 1u, rx) == 6u);
        if (rx[0] == OTA_STATE_BUSY_FLUSH) {
            /* Busy rejection check during flush */
            if (blk + 1u < total_blocks) {
                uint8_t bad_wr[36];
                build_write(bad_wr, (uint16_t)(blk + 1u), img, 32u);
                assert(send_cmd(bad_wr, 36u, rx) == 2u && rx[0] == OTA_ERR_BUSY);
            }
            ota_poll();
            assert(send_cmd(st_tx, 1u, rx) == 6u);
            if (blk + 1u < total_blocks) {
                assert(rx[0] == OTA_STATE_RECEIVING);
            } else {
                assert(rx[0] == OTA_STATE_READY_COMMIT);
                assert(rx[4] == 100u);
            }
        }
    }

    build_commit(tx, OTA_MAGIC, img_crc);
    assert(send_cmd(tx, 10u, rx) == 2u && rx[0] == OTA_OK);
    ota_poll();

    assert(s_pre_reboot_count == 1);
    assert(s_reboot_app_count == 1);
    assert(memcmp(&sim_flash[OTA_ACTIVE_OFFSET], img, size) == 0);
    assert(memcmp(&sim_flash[OTA_STAGING_OFFSET], img, size) == 0);
    verify_mempack_intact();
}

static void test_crc_vectors(void)
{
    static const uint8_t vec[] = "123456789";
    assert(ota_crc8(vec, 9u) == 0xF4u);
    assert(ota_crc32(vec, 9u) == 0xCBF43926u);
}

static void test_get_info(void)
{
    reset_sim();
    uint8_t tx[1] = { OTA_CMD_GET_INFO };
    uint8_t rx[OTA_MAX_RX_LEN];
    uint8_t const base_flags = OTA_FLAG_OTA_SUPPORTED | OTA_FLAG_BOOTSEL_SUPP |
                               (FW_GIT_DIRTY ? OTA_FLAG_GIT_DIRTY : 0u);

    assert(send_cmd(tx, 1u, rx) == 20u);
    assert(memcmp(rx, "U2N64", 5u) == 0);
    assert(rx[5] == OTA_PROTOCOL_VERSION);
    assert(rx[6] == FW_VERSION_MAJOR);
    assert(rx[7] == FW_VERSION_MINOR);
    assert(rx[8] == FW_VERSION_PATCH);

    uint32_t const rx_hash = ((uint32_t)rx[9]  << 24) |
                             ((uint32_t)rx[10] << 16) |
                             ((uint32_t)rx[11] << 8)  |
                             ((uint32_t)rx[12]);
    assert(rx_hash == (uint32_t)FW_GIT_HASH);
    assert(rx[13] == OTA_STATE_IDLE);
    assert((((uint16_t)rx[14] << 8) | rx[15]) == 512u);
    assert((((uint16_t)rx[16] << 8) | rx[17]) == 32u);
    assert(rx[18] == base_flags);

    s_mempack_dirty = true;
    assert(send_cmd(tx, 1u, rx) == 20u);
    assert(rx[18] == (uint8_t)(base_flags | OTA_FLAG_MEMPACK_DIRTY));
}

static void test_synthetic_multi_sector_update(void)
{
    reset_sim();
    /* Non-multiple of 32 and spanning 3 sectors (> 8 KB) */
    uint32_t const sz = 9005u;
    uint8_t *img = (uint8_t *)malloc(sz);
    assert(img != NULL);
    make_synthetic_image(img, sz);
    stream_full_image(img, sz, true);
    free(img);
}

static void test_error_cases(void)
{
    reset_sim();
    uint8_t tx[36], rx[OTA_MAX_RX_LEN];

    /* WRITE before BEGIN */
    uint8_t dummy[32] = { 0 };
    build_write(tx, 0u, dummy, 32u);
    assert(send_cmd(tx, 36u, rx) == 2u && rx[0] == OTA_ERR_STATE);

    /* BEGIN bad CRC */
    build_begin(tx, OTA_MAGIC, 1024u, 0x12345678u);
    tx[13] ^= 0xFFu;
    assert(send_cmd(tx, 14u, rx) == 2u && rx[0] == OTA_ERR_CRC);

    /* BEGIN bad magic */
    build_begin(tx, 0xDEADBEEFu, 1024u, 0x12345678u);
    assert(send_cmd(tx, 14u, rx) == 2u && rx[0] == OTA_ERR_MAGIC);

    /* BEGIN bad sizes */
    build_begin(tx, OTA_MAGIC, 128u, 0u);
    assert(send_cmd(tx, 14u, rx) == 2u && rx[0] == OTA_ERR_SIZE);
    build_begin(tx, OTA_MAGIC, OTA_MAX_IMAGE_SIZE + 1u, 0u);
    assert(send_cmd(tx, 14u, rx) == 2u && rx[0] == OTA_ERR_SIZE);

    /* BEGIN valid then bad SEQ */
    build_begin(tx, OTA_MAGIC, 1024u, 0u);
    assert(send_cmd(tx, 14u, rx) == 2u && rx[0] == OTA_OK);
    build_write(tx, 1u, dummy, 32u);
    assert(send_cmd(tx, 36u, rx) == 2u && rx[0] == OTA_ERR_SEQ);

    /* Bad CRC32 on completed image -> OTA_ERR_VERIFY_CRC */
    uint8_t bad_img[1024];
    make_synthetic_image(bad_img, sizeof(bad_img));
    build_begin(tx, OTA_MAGIC, sizeof(bad_img), ota_crc32(bad_img, sizeof(bad_img)) ^ 1u);
    assert(send_cmd(tx, 14u, rx) == 2u && rx[0] == OTA_OK);
    for (uint16_t i = 0; i < sizeof(bad_img) / 32u; i++) {
        build_write(tx, i, bad_img + i * 32u, 32u);
        assert(send_cmd(tx, 36u, rx) == 2u && rx[0] == OTA_OK);
    }
    ota_poll();
    uint8_t st[1] = { OTA_CMD_STATUS };
    assert(send_cmd(st, 1u, rx) == 6u && rx[0] == OTA_STATE_ERROR && rx[1] == OTA_ERR_VERIFY_CRC);

    /* Bad boot2 CRC -> OTA_ERR_BAD_BOOT2 */
    bad_img[10] ^= 0xFFu;
    assert(ota_validate_image(bad_img, sizeof(bad_img), ota_crc32(bad_img, sizeof(bad_img))) == OTA_ERR_BAD_BOOT2);

    /* Bad vector table -> OTA_ERR_BAD_VECTOR */
    make_synthetic_image(bad_img, sizeof(bad_img));
    put_le32(bad_img + 0x104u, 0x100001F6u); /* non-Thumb */
    assert(ota_validate_image(bad_img, sizeof(bad_img), ota_crc32(bad_img, sizeof(bad_img))) == OTA_ERR_BAD_VECTOR);
}

static void test_bootsel(void)
{
    reset_sim();
    uint8_t tx[6], rx[2];

    build_bootsel(tx, 0x11223344u);
    assert(send_cmd(tx, 6u, rx) == 2u && rx[0] == OTA_ERR_MAGIC);
    ota_poll();
    assert(s_reboot_bootsel_count == 0);

    build_bootsel(tx, OTA_MAGIC);
    assert(send_cmd(tx, 6u, rx) == 2u && rx[0] == OTA_OK);
    ota_poll();
    assert(s_pre_reboot_count == 1);
    assert(s_reboot_bootsel_count == 1);
}

static void test_real_firmware_binary(void)
{
    FILE *f = fopen("build/usb2n64_adapter.bin", "rb");
    if (f == NULL) {
        printf("Skipping real binary test (build/usb2n64_adapter.bin not found).\n");
        return;
    }

    assert(fseek(f, 0, SEEK_END) == 0);
    long fsize = ftell(f);
    assert(fsize >= (long)OTA_MIN_IMAGE_SIZE && fsize <= (long)OTA_MAX_IMAGE_SIZE);
    assert(fseek(f, 0, SEEK_SET) == 0);

    uint8_t *img = (uint8_t *)malloc((size_t)fsize);
    assert(img != NULL);
    assert(fread(img, 1u, (size_t)fsize, f) == (size_t)fsize);
    fclose(f);

    reset_sim();
    stream_full_image(img, (uint32_t)fsize, false);
    printf("Real firmware binary (%ld bytes) passed full OTA staging + commit simulation.\n", fsize);
    free(img);
}

int main(void)
{
    test_crc_vectors();
    test_get_info();
    test_synthetic_multi_sector_update();
    test_error_cases();
    test_bootsel();
    test_real_firmware_binary();
    printf("All OTA unit tests passed.\n");
    return 0;
}
