# Target board: rpi (default), radxa, orange
#   make                  -> Raspberry Pi
#   make BOARD=radxa      -> Radxa Zero 3W   (or: make radxa)
#   make BOARD=orange     -> Orange Pi Zero 2W (or: make orange)
BOARD ?= rpi

ifeq ($(BOARD),rpi)
  BOARD_DEF =
else ifeq ($(BOARD),radxa)
  BOARD_DEF = -DRADXA
else ifeq ($(BOARD),orange)
  BOARD_DEF = -DORANGE
else
  $(error Unknown BOARD '$(BOARD)' - use rpi, radxa or orange)
endif

# Directories
BUILD_DIR = ../build
INCLUDE_DIR = ../include
LIBSERUM_DIR = ../../libserum

# Compiler and flags
CC  = g++
CFLAGS  = $(BOARD_DEF) $(INCDIR) -I$(LIBSERUM_DIR)/src -I$(INCLUDE_DIR)
LDFLAGS = -L../../libserum/build -Wl,-Bstatic -lserum -Wl,-Bdynamic -lgpiod

# Source files and objects
SRCS            = ../include/pin2mmi.c \
                  ../include/log.c \
                  ../include/frame_reader.c
OBJS            = $(SRCS:.c=.o)

# Target executable
TARGET = $(BUILD_DIR)/spi-serum

# Default target
all: $(BUILD_DIR) $(TARGET)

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
$(BUILD_DIR)/spi-serum: spi-serum.o ../include/frame_reader.o ../include/pin2mmi.o ../include/log.o
	$(CC) $(INCDIR) -o $@ $^ $(LDFLAGS)

# Generic rule for object files
%.o: %.c .board
	$(CC) -c $< $(CFLAGS) -o $@

# Clean build artifacts
clean:
	rm -f $(OBJS) $(TARGET) *.o .board

# Phony targets
.PHONY: all clean rpi radxa orange FORCE
