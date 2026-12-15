
#pragma once

#include <stdint.h>
#include <linux/fb.h>

// Hardware definitions
#if defined(RADXA) // Radxa Zero 3W 
	#define UART_DEVICE "/dev/ttyS2" 
	#define SPI_DEVICE "/dev/spidev3.0"
	#define GPIOCHIP2 "/dev/gpiochip3"
	#define GPIO2 17
	#define GPIOCHIP1 "/dev/gpiochip4"
	#define GPIO1 25
#elif defined(ORANGE) // Orange Pi Zero 2W
	#define UART_DEVICE "/dev/ttyS0" 
	#define SPI_DEVICE "/dev/spidev1.0"
	#define GPIOCHIP2 "/dev/gpiochip1"
	#define GPIO2 262
	#define GPIOCHIP1 "/dev/gpiochip1"
	#define GPIO1 233
#else	// Raspberry Pi  
	#define UART_DEVICE "/dev/ttyAMA0" 
	#define SPI_DEVICE "/dev/spidev0.0"
	#define GPIOCHIP2 "/dev/gpiochip0"
	#define GPIO2 25
	#define GPIOCHIP1 "/dev/gpiochip0"
	#define GPIO1 7
#endif

#define BITS_PER_CHANNEL 6

#define PANEL_RGB 0
#define PANEL_RBG 1
#define PANEL_GRB 2
#define PANEL_GBR 3
#define PANEL_BRG 4
#define PANEL_BGR 5

#define DUMP_WITH_TICK 0
#define DUMP 1
#define CONFIG 2
#define PALETTE 3
#define PLANES_4 4
#define PLANES_6 5
#define PLANES_8 6
#define PLANES_N 7
#define RGB 8
#define RAW 9
#define SPI_NORMAL 10
#define SPI_RGB 11
#define SPI_EXTERNAL_RGB 12
#define SPI_DUMP 13

#define HEADER_SIZE 4
#define TX_BUFFER_SIZE 256

typedef struct rgb24 {
	unsigned char red;
	unsigned char green;
	unsigned char blue;
} rgb24;


typedef enum {
	MMI_SPI_OFF = 0,
	MMI_SPI_NORMAL,
	MMI_SPI_RGB,
	MMI_SPI_EXTERNAL_RGB,
	MMI_SPI_DUMP
}MMI_STATUS_t;

typedef enum { 	
	VirtualPinball,
	WPC ,
	SAM ,
	WhiteStar ,
	Spike ,
	DataEast ,
	Gottlieb1 ,
	Gottlieb2 ,
	Gottlieb3 ,
	Capcom ,
	AlvinG ,
	Spooky,
	DE128x16,
	Inder,
	Sleic,
	HomePin,
	SysXDMD,
	SEGA192x64 = 25,
	DotMation = 26,
	Capcom256 = 30
} DeviceMode;
	
typedef enum { 	
	PIN2DMD = 0,
	PIN2DMD_XL ,
	PIN2DMD_HD
} DeviceType;
	

#define	RESET 0x00
#define SWITCHMODE 0x02
#define SENDSETTINGS 0x10
#define	READSETTINGS 0x20
#define	DISPLAYUID 0xFF

typedef struct configDescriptor {
	unsigned char mode = VirtualPinball;
	unsigned char palette = 0x00;
	unsigned char smartDMD[8] = {0x0f, 0x0a, 0x0f, 0x0c, 0x0f, 0x00, 0x0f, 0x0f};
	unsigned char foo[6];
	unsigned char buffermode = 0x00;
	unsigned char scaler = 0x00;
	unsigned char copyPalToFlash = 0x00;
	unsigned char mmi = 0x00;
	unsigned char rgbseq = 0x01;
	unsigned char enhancer = 0x01;
	unsigned char rgbbrightness = 0x1E;
} configDescriptor;

int setupGpio();

int setupUart();
void sendUart( uint8_t* TransferBuffer, int len );
void readUart( uint8_t* TransferBuffer, int len );
int setupSpi();
void readSpi( uint8_t* rxBuffer, int len );
void transferSpi( uint8_t* txBuffer, uint8_t* rxBuffer );

void getConfig();

void init( uint8_t spi_init, bool withReset = false );
void deInit();

uint8_t* create_FrameBuffer( int width, int height, DeviceMode deviceMode, uint8_t* source, uint8_t* dest,
                             uint8_t* palette = (uint8_t*)0, bool rgb565 = false );

uint8_t* create_FrameFromRGB24( uint16_t width, uint16_t height, rgb24* rgb24source, uint8_t* dest );
uint8_t* create_FrameFromRGB24HD( uint16_t width, uint16_t height, uint8_t* rgbsource, uint8_t* dest, bool rgb565 = false);
uint8_t* create_FrameFromRGB565( uint16_t width, uint16_t height, uint16_t* rgb565source, uint8_t* dest );
uint8_t* create_FrameFromRGB565HD( uint16_t width, uint16_t height, uint16_t* rgbsource, uint8_t* dest );
								  
uint8_t* scaleHD( uint16_t destWidth, uint16_t destHeight, uint8_t* src, uint8_t* dest , int byteSize);
uint8_t* scaleDouble( uint16_t destWidth, uint16_t destHeight, uint8_t* src, uint8_t* dest , int byteSize);

uint8_t* create_RGBFromFrame(uint16_t width, uint16_t height, uint8_t* src, uint8_t* dest, bool rgb565 = false );
uint8_t* create_RGBHDFromFrame(uint16_t width, uint16_t height, uint8_t* src, uint8_t* dest, bool rgb565 = false);

int fb_init (struct fb_var_screeninfo* vinfo);
void fb_clear( int fb_fd, struct fb_var_screeninfo vinfo );
void fb_displayRGB565( int fb_fd, struct fb_var_screeninfo vinfo , uint16_t* img, int src_w, int src_h, int mode);
void fb_displayRGB( int fb_fd, struct fb_var_screeninfo vinfo , rgb24* img, int src_w, int src_h, int mode);
void fb_deInit (int fb_fd);

int32_t millis( void );
void dump_screen( uint32_t tick, uint8_t* p );
void dump_file_init(char* filePath, char* filePathRaw);
void dump_file(char* filePath, char* filePathRaw, uint32_t tick , uint8_t* p, uint8_t* raw);

extern DeviceMode deviceMode;
extern uint8_t numberOfPlanes;
extern int planesize;
extern uint8_t defaultPalette;
extern bool rawDump;
extern const uint8_t* GAMMA_TABLE;
extern uint8_t cmd[][4];
extern char UIDString[16];
extern MMI_STATUS_t Mmi_Status;
extern char versionString[6];
extern DeviceType deviceType;
extern int uart_fd, spi_fd;
extern struct gpiod_line_request *gpio1_request;
extern struct gpiod_line_request *gpio2_request;

extern int RX_BUFFER_SIZE;
extern int DISPLAYBUFFER_SIZE;
extern int WIDTH;
extern int HEIGHT;
extern int CHUNK_SIZE;
