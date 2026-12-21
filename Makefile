EE_BIN = main.elf
EE_OBJS = Src/main.o Src/freesd_irx.o Src/audsrv_irx.o

GSKIT ?= $(PS2DEV)/gsKit

EE_CFLAGS += -O2 -Wall
EE_INCS += -I$(GSKIT)/include
EE_LDFLAGS += -L$(GSKIT)/lib
EE_LIBS = -lgskit -ldmakit -laudsrv -lpad -lpatches -lm -lc -lkernel

all: $(EE_BIN)

Src/freesd_irx.c: $(PS2SDK)/iop/irx/freesd.irx
	bin2c $< $@ freesd_irx

Src/audsrv_irx.c: $(PS2SDK)/iop/irx/audsrv.irx
	bin2c $< $@ audsrv_irx

clean:
	rm -f $(EE_BIN) $(EE_OBJS) Src/freesd_irx.c Src/audsrv_irx.c

include $(PS2SDK)/samples/Makefile.pref
include $(PS2SDK)/samples/Makefile.eeglobal
