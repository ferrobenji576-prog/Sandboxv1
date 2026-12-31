EE_BIN  = sandbox.elf
EE_SRCS = src/main.c
EE_LIBS = -lgskit -ldmakit -lpad -lm

EE_CFLAGS += -O2 -Wall

DIST_DIR = out

include $(PS2SDK)/samples/Makefile.pref
include $(PS2SDK)/samples/Makefile.eeglobal

# Compila y deja el ELF junto con los datos listos para copiar a la PS2
dist: $(EE_BIN)
	mkdir -p $(DIST_DIR)
	cp $(EE_BIN) $(DIST_DIR)/
	cp -r data/. $(DIST_DIR)/

.PHONY: dist
