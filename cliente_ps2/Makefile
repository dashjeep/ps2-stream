EE_BIN = PStream.elf
EE_OBJS = main.o irx_ps2dev9.o irx_netman.o irx_smap.o irx_audsrv.o

EE_OPTFLAGS = -O3
EE_INCS += -I$(GSKIT)/include -I$(PS2SDK)/ee/include -I$(PS2SDK)/common/include
EE_LDFLAGS += -L$(GSKIT)/lib -L$(PS2SDK)/ee/lib
EE_LIBS = -lgskit -ldmakit -ldebug -lpad -laudsrv -lps2ip -lnetman -lpatches -lm -lc -lkernel

BIN2C = $(PS2SDK)/bin/bin2c

.PHONY: all clean

all: $(EE_BIN)

irx_ps2dev9.c: $(PS2SDK)/iop/irx/ps2dev9.irx
	$(BIN2C) $< $@ ps2dev9_irx

irx_netman.c: $(PS2SDK)/iop/irx/netman.irx
	$(BIN2C) $< $@ netman_irx

irx_smap.c: $(PS2SDK)/iop/irx/smap.irx
	$(BIN2C) $< $@ smap_irx

irx_audsrv.c: $(PS2SDK)/iop/irx/audsrv.irx
	$(BIN2C) $< $@ audsrv_irx

clean:
	rm -f $(EE_BIN) $(EE_OBJS) irx_ps2dev9.c irx_netman.c irx_smap.c irx_audsrv.c

include $(PS2SDK)/samples/Makefile.pref
include $(PS2SDK)/samples/Makefile.eeglobal
