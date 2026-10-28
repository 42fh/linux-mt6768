/* SPDX-License-Identifier: GPL-2.0-only */
/* Private prelude derives from MediaTek mt6768.c pinned in ../SOURCE.json;
 * cross-checked against the UART handset stock wmt_drv.ko disassembly. Shared
 * RGU/SPM/infra remain owned by reset/genpd/syscon, not raw MMIO here.
 */
struct consys_boot_reg {
 unsigned int bank;
 u32 offset, mask, value, read_mask;
};
/* 180c1204: vendor explicitly names bit0 as ACK_ENABLE. The vendor writes
 * 0x600 in the upper byte without checking retention. Rephone readback was0,
 * while bit0 was changed and restored correctly. Preserve that vendor write,
 * but do not invent readable semantics for the undocumented upper field.
 * Raw before/programmed/after words stay available for review.
 */
static const struct consys_boot_reg boot_regs[CONSYS_BOOT_REGS] = {
 { 0, 0x200, 0x0000ffff, 0x00000708, 0x0000ffff }, /* co-clock: WMT_SOC.cfg flag1 */
 { 0, 0x204, 0x0000ff01, 0x00000600, 0x00000001 },
 { 1, 0x150, 0x00200000, 0x00000000, 0x00200000 }, /* EMI control: hardware mode */
 { 0, 0x600, 0x00800000, 0x00800000, 0x00800000 }, /* toppose_restore_done */
 { 2, 0x034, 0x00180000, 0x00080000, 0x00180000 }, /* WPLL setting */
};
static void __iomem *boot_register(struct consys_native *d, unsigned int i)
{
 void __iomem *banks[] = { d->misc_on, d->mcu, d->afe };
 return banks[boot_regs[i].bank] + boot_regs[i].offset;
}
static int native_mcu_start(struct consys_native *d)
{
 unsigned int i;
 int ret;
 u32 value;

 if (!d->active || !d->domain_on || d->quarantined || d->boot.dirty)
  return -EUCLEAN;
 d->boot.ready_before = readl(d->mcu + 0x600);
 /* A stale marker cannot prove this reset release booted firmware. */
 if (d->boot.ready_before == 0x1d1e)
  return -ESTALE;
 for (i = 0; i < CONSYS_BOOT_REGS; i++) {
  void __iomem *reg = boot_register(d, i);
  d->boot.before[i] = readl(reg);
  value = (d->boot.before[i] & ~boot_regs[i].mask) | boot_regs[i].value;
  d->boot.dirty |= BIT(i); /* before a potentially partial write */
  writel(value, reg);
  d->boot.programmed[i] = readl(reg);
  if ((d->boot.programmed[i] & boot_regs[i].read_mask) !=
      (boot_regs[i].value & boot_regs[i].read_mask))
   return -EIO;
 }
 dev_info(d->dev, "MCU diagnostic: prelude verified; releasing reset\n");
 d->boot.released = true; /* deassert failure may still be partial */
 ret = reset_control_deassert(held_reset);
 if (ret)
  return ret;
 ret = readl_poll_timeout(d->mcu + 0x600, d->boot.ready_after,
                         d->boot.ready_after == 0x1d1e, 20000, 300000);
 dev_info(d->dev, "MCU diagnostic: ready=%08x result=%d\n",
          d->boot.ready_after, ret);
 return ret;
}
static int native_mcu_stop(struct consys_native *d)
{
 int i, ret;
 u32 value;

 ret = reset_control_assert(held_reset);
 if (ret)
  return quarantine(d, ret);
 /* Private registers must be restored with reset held and CONN still on. */
 for (i = CONSYS_BOOT_REGS - 1; i >= 0; i--) {
  void __iomem *reg;
  if (!(d->boot.dirty & BIT(i)))
   continue;
  reg = boot_register(d, i);
  value = (readl(reg) & ~boot_regs[i].mask) |
          (d->boot.before[i] & boot_regs[i].mask);
  writel(value, reg);
  d->boot.after[i] = readl(reg);
  if ((d->boot.after[i] & boot_regs[i].read_mask) !=
      (d->boot.before[i] & boot_regs[i].read_mask))
   return quarantine(d, -EIO);
  d->boot.dirty &= ~BIT(i);
 }
 /* Stop the whole domain before AP clears firmware or revokes permissions. */
 ret = quiesce_resources(d);
 if (!ret)
  d->boot.stopped = true;
 return ret;
}
