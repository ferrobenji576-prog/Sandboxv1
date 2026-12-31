EE_BIN  = sandbox.elf
EE_SRCS = src/main.c

GSKIT ?= /usr/local/ps2dev/gsKit
EE_INCS    += -I$(GSKIT)/ee/gs/include -I$(GSKIT)/ee/dma/include
EE_LDFLAGS += -L$(GSKIT)/lib
EE_LIBS     = -lgskit -ldmakit -lpad -lm

EE_CFLAGS += -O2 -Wall

DIST_DIR = out

include $(PS2SDK)/samples/Makefile.pref
include $(PS2SDK)/samples/Makefile.eeglobal

dist: $(EE_BIN)
	mkdir -p $(DIST_DIR)
	cp $(EE_BIN) $(DIST_DIR)/
	cp -r data/. $(DIST_DIR)/

.PHONY: dist
