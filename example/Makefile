# Target board: rpi (default), radxa, orange
#   make                  -> Raspberry Pi
#   make BOARD=radxa      -> Radxa Zero 3W   (or: make radxa)
#   make BOARD=orange     -> Orange Pi Zero 2W (or: make orange)
BOARD           ?= rpi

ifeq ($(BOARD),rpi)
  BOARD_DEF     =
else ifeq ($(BOARD),radxa)
  BOARD_DEF     = -DRADXA
else ifeq ($(BOARD),orange)
  BOARD_DEF     = -DORANGE
else
  $(error Unknown BOARD '$(BOARD)' - use rpi, radxa or orange)
endif

# Compiler and flags
CC              = g++
CFLAGS          = -g $(BOARD_DEF) $(INCDIR)
LDFLAGS         = -lgpiod

# Directories
HOME_DIR        = $(HOME)
BUILD_DIR       = ../build
INC_DIRS        = /usr/local/include ../include
INCDIR          = $(foreach dir,$(INC_DIRS),-I$(dir))
LIBDIR          = /usr/local/lib/

# Source files and objects
SRCS            = ../include/pin2mmi.c \
                  ../include/log.c \
                  ../include/frame_reader.c
OBJS            = $(SRCS:.c=.o)

# Targets
TARGETS         = $(BUILD_DIR)/dmd_player \
                  $(BUILD_DIR)/dump_dmd \
                  $(BUILD_DIR)/display_ppm \
                  $(BUILD_DIR)/screenmirror \
                  $(BUILD_DIR)/spi_loop \
                  $(BUILD_DIR)/reset

# Default target
all: $(BUILD_DIR) $(TARGETS)

# Convenience targets: make radxa / make orange / make rpi
rpi radxa orange:
	$(MAKE) BOARD=$@ all

# Remember which board the objects were built for. If BOARD changes,
# .board gets a new timestamp and all objects are rebuilt automatically.
.board: FORCE
	@echo "$(BOARD)" | cmp -s - $@ || echo "$(BOARD)" > $@
FORCE:

# Create build directory
$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

# Build targets
$(BUILD_DIR)/dmd_player: dmd_player.o ../include/frame_reader.o ../include/pin2mmi.o ../include/log.o
	$(CC) -I$(INCDIR) -o $@ $^ $(LDFLAGS)

$(BUILD_DIR)/dump_dmd: dump_dmd.o ../include/pin2mmi.o ../include/log.o
	$(CC) -I$(INCDIR) -o $@ $^ $(LDFLAGS)

$(BUILD_DIR)/display_ppm: display_ppm.o ../include/pin2mmi.o ../include/log.o
	$(CC) -I$(INCDIR) -o $@ $^ $(LDFLAGS)

$(BUILD_DIR)/screenmirror: screenmirror.o ../include/pin2mmi.o ../include/log.o
	$(CC) -I$(INCDIR) -o $@ $^ $(LDFLAGS)

$(BUILD_DIR)/spi_loop: spi_loop.o ../include/pin2mmi.o ../include/log.o
	$(CC) -I$(INCDIR) -o $@ $^ $(LDFLAGS)

$(BUILD_DIR)/reset: reset.o ../include/pin2mmi.o ../include/log.o
	$(CC) -I$(INCDIR) -o $@ $^ $(LDFLAGS)

# Generic rule for object files
%.o: %.c .board
	$(CC) -c $< $(CFLAGS) -o $@

# Clean build artifacts
clean:
	rm -f *.o $(TARGETS) ../include/*.o .board

.PHONY: all clean rpi radxa orange FORCE
