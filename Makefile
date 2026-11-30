# Makefile — à lancer SUR la BeagleBone :  make
# Produit pwm_pot.ko (module noyau) et pwm-pot.dtbo (overlay Device Tree)

ifneq ($(KERNELRELEASE),)
# --- appelé par le système de build du noyau ---
obj-m := pwm_pot.o

else
# --- appelé par toi : make ---
KDIR ?= /lib/modules/$(shell uname -r)/build
PWD  := $(shell pwd)

# Format des broches de la carte (#pinctrl-cells = 1 ou 2), lu dans le Device Tree actuel
PINCTRL_CELLS ?= $(shell f=$$(find /proc/device-tree -path '*pinmux@800*' -name '*pinctrl-cells' 2>/dev/null | head -1); \
                   if [ -n "$$f" ]; then od -An -tu4 --endian=big "$$f" | tr -d ' \n'; else echo 1; fi)

# Si config-pin existe (images avec cape-universal), c'est lui qui règle la broche P9_14
ifeq ($(shell command -v config-pin 2>/dev/null),)
PINMUX ?= 1
else
PINMUX ?= 0
endif

all: module dtbo

module:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

dtbo: pwm-pot.dtbo

pwm-pot.dtbo: pwm-pot-overlay.dts
	cpp -nostdinc -undef -x assembler-with-cpp -P \
	    -DPINCTRL_CELLS=$(PINCTRL_CELLS) -DPINMUX=$(PINMUX) $< > pwm-pot.tmp.dts
	dtc -@ -q -I dts -O dtb -o $@ pwm-pot.tmp.dts
	@echo ">> overlay $@ OK (pinctrl-cells=$(PINCTRL_CELLS), pinmux=$(PINMUX))"

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
	rm -f pwm-pot.dtbo pwm-pot.tmp.dts

.PHONY: all module dtbo clean

endif
