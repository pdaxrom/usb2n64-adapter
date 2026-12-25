# USB2N64 Adapter — Joybus Firmware Info & OTA Protocol Specification

**Protocol Version:** `1`  
**Firmware Architecture:** Option A — Staging Slot + RAM Self-Copy (`PICO_COPY_TO_RAM=1`)  
**Firmware Image Format:** Raw RP2040 binary (`usb2n64_adapter.bin`, starts with 256-byte `boot2` at offset `0x000000`)

---

## 1. RP2040 Flash Memory Map (2 MB)

| Region | Offset Range | Size | Purpose |
| :--- | :--- | :--- | :--- |
| **Active Slot** | `0x000000 .. 0x07FFFF` | 512 KB | Running firmware (`boot2` + vector table + code) |
| **Staging Slot** | `0x080000 .. 0x0FFFFF` | 512 KB | Temporary OTA image destination during upload |
| **Unused** | `0x100000 .. 0x1F7FFF` | 992 KB | Reserved |
| **Controller Pak** | `0x1F8000 .. 0x1FFFFF` | 32 KB | Saved N64 mempack data (untouched by OTA) |

- **Image size limits:** `512` bytes minimum, `524288` bytes (`512 KB`) maximum.
- **Sector size:** `4096` bytes (`128` chunks of `32` bytes).
- **Do NOT use `.uf2` or `.elf`:** the OTA payload must be the raw `usb2n64_adapter.bin` file.

---

## 2. Transport & Framing Rules

- **Bus:** Standard N64 Joybus via PIF-NUS (`osSiRawStartDma` / `libdragon` `joybus_exec_async`).
- **PIF RAM budget:** Largest command is `0xE2` (`TX = 36`, `RX = 2`), which requires `tx_len + rx_len + 2 = 40` bytes in a PIF channel frame — fits safely in the 64-byte PIF RAM buffer for any controller port (`0..3`).
- **Byte order:** All multi-byte protocol fields (`magic`, `size`, `crc32`, `seq`, `max_image_kb`, `chunk_size`) are **big-endian**. Firmware payload bytes inside `0xE2` are sent **raw / verbatim** in file order.
- **Magic key:** `0x55324E36` (`"U2N6"` in ASCII: `55 32 4E 36`).
- **No flash I/O in Joybus IRQ:** The adapter buffers 32-byte chunks in a 4 KB RAM buffer and returns `OTA_OK` immediately. When a 4 KB sector completes (or on the final chunk), the adapter enters `OTA_STATE_BUSY_FLUSH` while erasing and programming the staging sector in the background (~40–80 ms).
- **Uniqueness:** Opcodes `0xE0..0xE5` do not collide with any standard N64 controller (`0x00`, `0x01`, `0x02`, `0x03`, `0xFF`) or Randnet keyboard (`0x13`) command.

---

## 3. Command Reference

### `0xE0` — `GET_INFO`
Returns adapter identity, protocol version, firmware version, short Git commit hash, OTA state, limits, and status flags.

- **TX (1 byte):** `[0xE0]`
- **RX (20 bytes):**

| Offset | Size | Field | Description |
| :---: | :---: | :--- | :--- |
| 0 | 5 | `signature` | ASCII `"U2N64"` (`55 32 4E 36 34`) |
| 5 | 1 | `proto_ver` | OTA protocol version (`1`) |
| 6 | 1 | `fw_major` | Firmware major version |
| 7 | 1 | `fw_minor` | Firmware minor version |
| 8 | 1 | `fw_patch` | Firmware patch version |
| 9 | 4 | `git_hash` | Big-endian 32-bit short Git commit hash (8 hex digits; `0x00000000` if built without git) |
| 13 | 1 | `state` | Current `ota_state_t` (see Section 4) |
| 14 | 2 | `max_image_kb` | Big-endian max firmware image size in KB (`512`) |
| 16 | 2 | `chunk_size` | Big-endian chunk payload size in bytes (`32`) |
| 18 | 1 | `flags` | Bitfield (see below) |
| 19 | 1 | `crc8` | CRC-8/SMBUS over RX bytes `0..18` |

**`flags` bits:**
- `0x01`: OTA update supported (`0xE1..0xE4`)
- `0x02`: BOOTSEL reboot supported (`0xE5`)
- `0x04`: Controller Pak has unsaved dirty sectors in RAM (will be flushed automatically before reboot)
- `0x08`: Dirty working tree at build time (`git diff --quiet HEAD` non-zero)

> **Detection note:** Standard N64 controllers do not respond to `0xE0` (SI timeout / PIF error bit `0x80`). Verify both the `"U2N64"` signature and `crc8` before treating a port as a USB2N64 adapter.

---

### `0xE1` — `OTA_BEGIN`
Starts (or restarts from `IDLE` / `RECEIVING` / `READY_COMMIT` / `ERROR`) an OTA session.

- **TX (14 bytes):**

| Offset | Size | Field | Description |
| :---: | :---: | :--- | :--- |
| 0 | 1 | `opcode` | `0xE1` |
| 1 | 4 | `magic` | `0x55324E36` (big-endian) |
| 5 | 4 | `image_size` | Firmware `.bin` size in bytes (big-endian, `512..524288`) |
| 9 | 4 | `image_crc32` | IEEE 802.3 CRC-32 of the entire `.bin` (big-endian) |
| 13 | 1 | `crc8` | CRC-8/SMBUS over TX bytes `0..12` |

- **RX (2 bytes):** `[status, crc8(status)]`

---

### `0xE2` — `OTA_WRITE`
Writes one sequential 32-byte firmware chunk.

- **TX (36 bytes):**

| Offset | Size | Field | Description |
| :---: | :---: | :--- | :--- |
| 0 | 1 | `opcode` | `0xE2` |
| 1 | 2 | `block_idx` | Zero-based chunk index (`0 .. total_blocks - 1`, big-endian) |
| 3 | 32 | `data` | Raw firmware bytes (pad unused tail of final chunk with `0xFF`) |
| 35 | 1 | `crc8` | CRC-8/SMBUS over TX bytes `0..34` |

- **RX (2 bytes):** `[status, crc8(status)]`
- **Idempotency:** Retrying `block_idx == last_accepted_block` (i.e. `next_block - 1`) returns `OTA_OK` without rewriting data. This safely handles a dropped RX ACK.
- **Sector flush:** On every 128th chunk (`(block_idx + 1) % 128 == 0`) and on the final chunk (`block_idx + 1 == total_blocks`), the adapter accepts the chunk with `OTA_OK` and immediately transitions to `OTA_STATE_BUSY_FLUSH`. Poll `0xE3` until state leaves `BUSY_FLUSH`.

---

### `0xE3` — `OTA_STATUS`
Polls current OTA state, last error, progress, and block counter. Safe to call at any time, including during `BUSY_FLUSH`.

- **TX (1 byte):** `[0xE3]`
- **RX (6 bytes):**

| Offset | Size | Field | Description |
| :---: | :---: | :--- | :--- |
| 0 | 1 | `state` | Current `ota_state_t` |
| 1 | 1 | `last_error` | Last `ota_status_t` error code |
| 2 | 2 | `next_block` | Next expected chunk index (big-endian) |
| 4 | 1 | `progress_pct` | `0..100` |
| 5 | 1 | `crc8` | CRC-8/SMBUS over RX bytes `0..4` |

---

### `0xE4` — `OTA_COMMIT`
Triggers copying the validated staging image to the active slot (`0x000000`), verifying it byte-for-byte, and rebooting into the new firmware.

- **TX (10 bytes):**

| Offset | Size | Field | Description |
| :---: | :---: | :--- | :--- |
| 0 | 1 | `opcode` | `0xE4` |
| 1 | 4 | `magic` | `0x55324E36` (big-endian) |
| 5 | 4 | `image_crc32` | Must match `image_crc32` passed in `OTA_BEGIN` (big-endian) |
| 9 | 1 | `crc8` | CRC-8/SMBUS over TX bytes `0..8` |

- **RX (2 bytes):** `[status, crc8(status)]`
- **Precondition:** Adapter must be in `OTA_STATE_READY_COMMIT` (staging validation passed: `boot2` CRC-32, Cortex-M0+ SP/Reset vector, and full IEEE CRC-32).
- **Reboot behavior:** After returning `OTA_OK`, the adapter flushes any dirty Controller Pak sectors, copies staging → active (~0.5–0.7 s for ~55 KB), verifies active == staging, and reboots via watchdog. Do **not** cut power during this ~1 second window.

---

### `0xE5` — `BOOTSEL`
Reboots the RP2040 into USB mass-storage BOOTSEL mode for recovery/manual flashing.

- **TX (6 bytes):**

| Offset | Size | Field | Description |
| :---: | :---: | :--- | :--- |
| 0 | 1 | `opcode` | `0xE5` |
| 1 | 4 | `magic` | `0x55324E36` (big-endian) |
| 5 | 1 | `crc8` | CRC-8/SMBUS over TX bytes `0..4` |

- **RX (2 bytes):** `[status, crc8(status)]`
- **Behavior:** After returning `OTA_OK`, flushes any dirty Controller Pak sectors and calls `reset_usb_boot(0, 0)`.

---

## 4. States & Status Codes

### `ota_state_t`
| Value | Name | Meaning |
| :---: | :--- | :--- |
| `0` | `OTA_STATE_IDLE` | No active OTA session |
| `1` | `OTA_STATE_RECEIVING` | Accepting `OTA_WRITE` chunks |
| `2` | `OTA_STATE_BUSY_FLUSH` | Erasing/programming 4 KB staging sector (and validating on final sector) |
| `3` | `OTA_STATE_READY_COMMIT` | Full image written to staging and validated; ready for `OTA_COMMIT` |
| `4` | `OTA_STATE_BUSY_COMMIT` | Copying staging → active and rebooting |
| `5` | `OTA_STATE_ERROR` | Final validation or commit failed; inspect `last_error` |

### `ota_status_t`
| Value | Name | Meaning |
| :---: | :--- | :--- |
| `0x00` | `OTA_OK` | Command accepted |
| `0x01` | `OTA_ERR_BUSY` | Busy flushing/committing flash; poll `0xE3` and retry |
| `0x02` | `OTA_ERR_CRC` | TX packet CRC-8 mismatch or wrong TX length |
| `0x03` | `OTA_ERR_MAGIC` | Magic key != `0x55324E36` |
| `0x04` | `OTA_ERR_SIZE` | Image size `< 512` or `> 524288` |
| `0x05` | `OTA_ERR_STATE` | Command invalid in current state |
| `0x06` | `OTA_ERR_SEQ` | Unexpected `block_idx` (neither `next_block` nor `next_block - 1`) |
| `0x07` | `OTA_ERR_VERIFY_CRC` | Image IEEE CRC-32 mismatch |
| `0x08` | `OTA_ERR_BAD_BOOT2` | RP2040 `boot2` CRC-32 (bytes `0..251` vs `252..255`) invalid |
| `0x09` | `OTA_ERR_BAD_VECTOR` | Initial SP or Reset vector at `0x100..0x107` invalid |
| `0x0A` | `OTA_ERR_FLASH` | Active slot read-back verification failed after copy |

---

## 5. CRC Algorithms & Test Vectors

### CRC-8/SMBUS (packet framing)
- Polynomial: `0x07`, Init: `0x00`, RefIn: `false`, RefOut: `false`, XorOut: `0x00`
- Test vector: `crc8("123456789", 9) == 0xF4`

```c
uint8_t ota_crc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0x00u;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8u; b++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}
```

### IEEE 802.3 CRC-32 (whole firmware image)
- Polynomial: `0xEDB88320` (reflected), Init: `0xFFFFFFFF`, XorOut: `0xFFFFFFFF`
- Test vector: `crc32("123456789", 9) == 0xCBF43926`

```c
uint32_t ota_crc32(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (uint8_t b = 0; b < 8u; b++) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return crc ^ 0xFFFFFFFFu;
}
```

---

## 6. Recommended N64 ROM Manager Update Flow

1. **Discover adapter:** For each controller port `0..3`, send `0xE0`. Check no SI error, `rx[0..4] == "U2N64"`, and `rx[19] == crc8(rx, 19)`. Display current version `rx[6].rx[7].rx[8]` and optional short git hash `rx[9..12]` (when non-zero; flag `rx[18] & 0x08` indicates `-dirty`).
2. **Prepare firmware:** Load `usb2n64_adapter.bin` from SD card. Verify `512 <= size <= (max_image_kb * 1024)`. Compute `image_crc32 = crc32(bin, size)`.
3. **Start session:** Send `0xE1` with `OTA_MAGIC`, `size`, `image_crc32`. Expect `OTA_OK`. (If `OTA_ERR_BUSY`, poll `0xE3` until not busy and retry.)
4. **Stream chunks:** For `block_idx = 0 .. ceil(size / 32) - 1`:
   - Copy up to 32 bytes from `bin[block_idx * 32]`; pad tail with `0xFF`.
   - Send `0xE2`.
   - Verify RX CRC-8.
   - On SI timeout, RX CRC error, `OTA_ERR_CRC`, or `OTA_ERR_BUSY`:
     - Wait briefly (e.g., 5–10 ms) and poll `0xE3` until `state != OTA_STATE_BUSY_FLUSH` (abort if `state == OTA_STATE_ERROR`).
     - Retry the same `block_idx` (safe/idempotent).
   - After every 128th chunk (and after the last chunk), poll `0xE3` until `state` leaves `OTA_STATE_BUSY_FLUSH`.
   - Update UI progress bar from `(block_idx + 1) * 100 / total_blocks` (or `rx[4]` from `0xE3`).
5. **Confirm staging ready:** Ensure `0xE3` reports `state == OTA_STATE_READY_COMMIT` (`3`). If `OTA_STATE_ERROR`, display `last_error` (`0x07`–`0x09`) and abort — the active firmware is still untouched.
6. **Commit:** Send `0xE4` with `OTA_MAGIC` and `image_crc32`. Expect `OTA_OK`.
7. **Wait & verify:** Wait ~1.5–2.0 seconds without cutting power (adapter copies staging → active and reboots). Poll `0xE0` again and confirm the new firmware version matches.
