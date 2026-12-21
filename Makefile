EE_BIN = demo.elf
EE_OBJS = src/main.o

EE_CFLAGS = -O2 -G0 -Wall
EE_LDFLAGS = -lgraph -lpad -lmath3d -lc -lkernel

all: $(EE_BIN)

$(EE_BIN): $(EE_OBJS)
	$(EE_CC) $(EE_CFLAGS) $(EE_OBJS) -o $@ $(EE_LDFLAGS)

src/%.o: src/%.c
	$(EE_CC) $(EE_CFLAGS) -c $< -o $@

clean:
	rm -f $(EE_OBJS) $(EE_BIN)

.PHONY: all clean
