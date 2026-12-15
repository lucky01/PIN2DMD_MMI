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

CXX=g++
CFLAGS=-Wall -O3 -march=native -mtune=native -flto=2 -g -Wextra -Wno-unused-parameter
CXXFLAGS=$(CFLAGS)
LDFLAGS = -lgpiod
INCDIR= -I/usr/local/include/ -I../include
LIBDIR = /usr/local/lib/
CFLAGS = -g $(BOARD_DEF) $(INCDIR)

# To compile Show_Image Anim_clock Show_IP
MAGICK_CXXFLAGS?=$(shell GraphicsMagick++-config --cppflags --cxxflags)
MAGICK_LDFLAGS?=$(shell GraphicsMagick++-config --ldflags --libs)

TARGETS = Show_Image Show_IP Anim_clock Get_GIF_delay Weather

all: $(TARGETS)

# Convenience targets: make radxa / make orange / make rpi
rpi radxa orange:
	$(MAKE) BOARD=$@ all

# Remember which board the objects were built for. If BOARD changes,
# .board gets a new timestamp and all objects are rebuilt automatically.
.board: FORCE
	@echo "$(BOARD)" | cmp -s - $@ || echo "$(BOARD)" > $@

Weather.o : Weather.c .board
	$(CXX) $(INCDIR) $(CXXFLAGS) $(MAGICK_CXXFLAGS) -c -o $@ $<

Weather: Weather.o
	$(CXX) $< ../include/pin2mmi.o ../include/log.o $(INCDIR) $(LDFLAGS) -lcurl -ljson-c -L$(LIBDIR) $(MAGICK_LDFLAGS) -o $@

Show_Image.o : Show_Image.c .board
	$(CXX) $(INCDIR) $(CXXFLAGS) $(MAGICK_CXXFLAGS) -c -o $@ $<

Show_Image: Show_Image.o
	$(CXX) $< ../include/pin2mmi.o ../include/log.o $(INCDIR) $(LDFLAGS) -L$(LIBDIR) $(MAGICK_LDFLAGS) -o $@ 

Get_GIF_delay.o : Get_GIF_delay.c .board
	$(CXX) $(INCDIR) $(CXXFLAGS) $(MAGICK_CXXFLAGS) -c -o $@ $<

Get_GIF_delay: Get_GIF_delay.o
	$(CXX) $< ../include/pin2mmi.o ../include/log.o $(INCDIR) $(LDFLAGS) -L$(LIBDIR) $(MAGICK_LDFLAGS) -o $@ 

Show_IP.o : Show_IP.c .board
	$(CXX) $(INCDIR) $(CXXFLAGS) $(MAGICK_CXXFLAGS) -c -o $@ $<

Show_IP: Show_IP.o
	$(CXX) $< ../include/pin2mmi.o ../include/log.o $(INCDIR) $(LDFLAGS) -L$(LIBDIR) $(MAGICK_LDFLAGS) -o $@ 

Anim_clock.o : Anim_clock.c .board
	$(CXX) $(INCDIR) $(CXXFLAGS) $(MAGICK_CXXFLAGS) -c -o $@ $<

Anim_clock: Anim_clock.o
	$(CXX) $< ../include/pin2mmi.o ../include/log.o $(INCDIR) $(LDFLAGS) -L$(LIBDIR) $(MAGICK_LDFLAGS) -o $@ 

%.o: %.c .board
	$(CC) -c $< $(CFLAGS) -o $@

# Clean build artifacts
clean:
	rm -f $(TARGETS) *.o .board


FORCE:
.PHONY: FORCE rpi radxa orange
