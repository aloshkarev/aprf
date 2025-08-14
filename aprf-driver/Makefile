MOD = aprf
KPATH :=/lib/modules/$(shell uname -r)/build
obj-m := aprf.o
ccflags-y += -O3 -march=native -pipe -std=gnu11
ldflags-y += -O3 -march=native -pipe

all:
	$(MAKE) -C $(KPATH) M=$(shell pwd) modules

clean:
	$(MAKE) -C $(KPATH) M=$(shell pwd) clean
