# SPDX-License-Identifier: GPL-2.0-only
obj-$(CONFIG_REPHONE_FT93XX_ID) += ft93xx-id.o
obj-$(CONFIG_REPHONE_VENC_TEST) += venc-m2m.o

# The standalone and queue paths report different sets of counters.
# Preserve their conditionals when generating the per-job reset list.
quiet_cmd_venc_reset = GEN     $@
      cmd_venc_reset = $(AWK) -F '[()]' '/^\#(if|elif|else|endif)/ {print} /^REPORT[(]/ {print $$2 " = 0;"}' $^ > $@

$(obj)/reset-venc.inc: $(src)/venc-stage.h $(src)/codec-isolation.h
	$(call cmd,venc_reset)

$(obj)/venc-m2m.o: $(obj)/reset-venc.inc
CFLAGS_venc-m2m.o += -I$(obj)
clean-files += reset-venc.inc
