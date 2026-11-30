/*
 * VL53L9CX register map (subset) – source: ST UM3683 "VL53L9CX programming guide"
 * and DS14879 Rev 9.
 *
 * I2C framing (DS14879 §4.1):
 *   - 7-bit address 0x29 (8-bit 0x52)
 *   - 16-bit register index, BIG endian (MSB first)
 *   - register content 32-bit, LITTLE endian (LSB first)
 *   - multi-byte access only word-aligned; bursts > 4 bytes need the fast clock
 *     (COMMAND = VL53L9_CMD_FAST_CLOCK)
 *   - no "write + repeated-start + read" on the same register -> use STOP between
 */
#pragma once

#define VL53L9_I2C_ADDR_7BIT        0x29
#define VL53L9_MODEL_ID_VALUE       0x53334C39u   /* "S3L9" */

/* --- Identification (read only) --- */
#define VL53L9_REG_DEVICE_MODEL_ID  0x0000  /* u32 */
#define VL53L9_REG_DEVICE_REVISION  0x0004  /* u32: [31:24]LOGIC_FE [23:16]LOGIC_BE [15:12]FE [11:8]BE [7:0]OPTICAL */
#define VL53L9_REG_UI_REVISION      0x0008  /* u16: MAJOR.MINOR */
#define VL53L9_REG_ROM_REVISION     0x000A  /* u16 */
#define VL53L9_REG_PATCH_REVISION   0x000C  /* u16 */

/* --- Status --- */
#define VL53L9_REG_FRAME_COUNTER    0x0028  /* u32 */
#define VL53L9_REG_TEMPERATURE      0x002C  /* s16, degC */
#define VL53L9_REG_ERROR_CODE       0x0064  /* u16 */
#define VL53L9_REG_ERROR_STATUS     0x0066  /* u8, sticky, bit7 = internal FW error */
#define VL53L9_REG_LDD_ERROR_1      0x0067  /* .. 0x006B */
#define VL53L9_REG_SYSTEM_FSM       0x008C  /* u8 */
#define VL53L9_REG_COMMAND_ERROR    0x008D  /* u8 */
#define VL53L9_REG_FRAME_READY      0x008E  /* u8, bit0 */
#define VL53L9_REG_FINAL_WIDTH      0x0091
#define VL53L9_REG_FINAL_HEIGHT     0x0092

#define VL53L9_FSM_READY_TO_BOOT    0x01
#define VL53L9_FSM_STANDBY          0x02
#define VL53L9_FSM_STREAMING        0x03

/* --- Command register --- */
#define VL53L9_REG_COMMAND          0x0400  /* u8, reads 0x00 when executed */
#define VL53L9_CMD_BOOT             1
#define VL53L9_CMD_START_STREAMING  2
#define VL53L9_CMD_STOP_STREAMING   3
#define VL53L9_CMD_READ_TEMPERATURE 4
#define VL53L9_CMD_TRIGGER_FRAME    5
#define VL53L9_CMD_ACK_FRAME        6
#define VL53L9_CMD_FAST_CLOCK       7
#define VL53L9_CMD_EXT_CLOCK        8

/* --- Boot settings (write in READY_TO_BOOT) --- */
#define VL53L9_REG_EXT_CLOCK        0x042C  /* u32, Hz, 6..27 MHz */
#define VL53L9_REG_INSTALL_PATCH    0x0430  /* bit0 = install patch on BOOT */
#define VL53L9_REG_VDDA_CFG         0x0438  /* 0 = 2.8 V (default), 1 = 3.3 V */
#define VL53L9_REG_VDDIO_CFG        0x0439  /* 0 = 1.2 V, 1 = 1.8 V (default) */
#define VL53L9_PATCH_WINDOW         0x1800  /* FW patch RAM window, 0x8000 bytes */

/* --- Ranging settings (standby) --- */
#define VL53L9_REG_SYNCHRO          0x047C  /* 0 slave(SYNC_IN), 1 manual, 2 autonomous */
#define VL53L9_REG_FRAME_PERIOD     0x0480  /* u32, us, 10000..1000000 */
#define VL53L9_REG_OUTPUT_IF        0x0484  /* 0 CSI-2, 1 I3C/control interface */

/* --- On-board EEPROM of STEVAL-VL53L9 (M24C64, 16-bit address) --- */
#define STEVAL_EEPROM_I2C_ADDR      0x55
