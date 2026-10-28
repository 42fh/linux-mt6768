/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef REPHONE_CONSYS_ROM_H
#define REPHONE_CONSYS_ROM_H
/* ROM layout derives from pinned MediaTek WMT structs and the UART handset stock
 * images. The low address byte is sequence metadata, not an EMI offset.
 * This validates structure/ranges, not authenticity or the undocumented CRC.
 * The 28-byte MCU patch is a different BTIF protocol and is not accepted here.
 */
#define CONSYS_ROM_COUNT 3
#define CONSYS_ROM_HEADER 48
struct consys_rom_spec {
 const char *name;
 u32 type, address, offset, limit;
};
static const struct consys_rom_spec consys_roms[CONSYS_ROM_COUNT] = {
 { "rephone/soc1_0_ram_mcu_1a_1_hdr.bin", 4, 0xf0000011, 0, 0x68000 },
 { "rephone/soc1_0_ram_bt_1a_1_hdr.bin", 0, 0xf0080011, 0x80000, 0x140000 },
 { "rephone/soc1_0_ram_wifi_1a_1_hdr.bin", 3, 0xf0140011, 0x140000, 0x400000 },
};
static int consys_rom_validate(const u8 *data, size_t size, unsigned int index,
                             u64 memory_size)
{
 const struct consys_rom_spec *spec;
 if (index >= CONSYS_ROM_COUNT || !data || size <= CONSYS_ROM_HEADER)
  return -EINVAL;
 spec = &consys_roms[index];
 if (memory_size != 0x400000 || memcmp(data + 16, "ALPS", 4) ||
     get_unaligned_be16(data + 20) != 0x8a00 ||
     get_unaligned_be16(data + 22) != 0x8a00 ||
     get_unaligned_le32(data + 24) != spec->address ||
     get_unaligned_be32(data + 28) != spec->type)
  return -EINVAL;
 if (size - CONSYS_ROM_HEADER > spec->limit - spec->offset)
  return -EFBIG;
 return 0;
}
#endif
