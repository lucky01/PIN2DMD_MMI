#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <signal.h>
#include <gpiod.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/time.h>
#include <termios.h>
#include <unistd.h>

#include "frame_reader.h"
#include "log.h"
#include "pin2mmi.h"
#include "serum-decode.h"
#include <getopt.h>
#include <pthread.h>

// 6-bit CIE 1931 lookup table
// Maps 8-bit input (0-255) to 6-bit output (0-63)
static const uint8_t lumConvTab_6bit[256] = {
      0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,
      0,     0,     0,     1,     1,     1,     1,     1,     1,     1,     1,     1,     1,     1,     1,     1,
      1,     1,     1,     1,     1,     1,     1,     1,     1,     1,     1,     1,     1,     2,     2,     2,
      2,     2,     2,     2,     2,     2,     2,     2,     2,     2,     2,     2,     2,     3,     3,     3,
      3,     3,     3,     3,     3,     3,     3,     3,     3,     4,     4,     4,     4,     4,     4,     4,
      4,     4,     5,     5,     5,     5,     5,     5,     5,     5,     5,     6,     6,     6,     6,     6,
      6,     6,     7,     7,     7,     7,     7,     7,     7,     8,     8,     8,     8,     8,     8,     9,
      9,     9,     9,     9,     9,    10,    10,    10,    10,    10,    11,    11,    11,    11,    11,    12,
     12,    12,    12,    12,    13,    13,    13,    13,    13,    14,    14,    14,    14,    15,    15,    15,
     15,    16,    16,    16,    16,    17,    17,    17,    17,    18,    18,    18,    19,    19,    19,    19,
     20,    20,    20,    21,    21,    21,    22,    22,    22,    22,    23,    23,    23,    24,    24,    24,
     25,    25,    25,    26,    26,    27,    27,    27,    28,    28,    28,    29,    29,    30,    30,    30,
     31,    31,    32,    32,    32,    33,    33,    34,    34,    34,    35,    35,    36,    36,    37,    37,
     37,    38,    38,    39,    39,    40,    40,    41,    41,    42,    42,    43,    43,    44,    44,    45,
     45,    46,    46,    47,    47,    48,    48,    49,    49,    50,    51,    51,    52,    52,    53,    53,
     54,    54,    55,    56,    56,    57,    57,    58,    59,    59,    60,    60,    61,    62,    62,    63,
};

uint32_t fWidth = 128, fHeight = 32;

// Make sure we can exit gracefully when Ctrl-C is pressed.
volatile bool interrupt_received = false;
static void InterruptHandler(int signo) {
  interrupt_received = true;
}

uint16_t palette565[] = {0x0000,
						 0x1082,
						 0x2104,
						 0x3186,
						 0x4228,
						 0x52AA,
						 0x632c,
						 0x73ae,
						 0x8c51,
						 0x9cd3,
						 0xad55,
						 0xbdd7,
						 0xce79,
						 0xdefb,
						 0xef7d,
						 0xffff
						 };
						 
static void serumLogCallback( const char* format, va_list args, const void* userData ) {
	(void)userData;
	char buffer[1024];
	vsnprintf( buffer, sizeof( buffer ), format, args );
	LOGTRACE( "%s", buffer );
}

typedef struct {
    int spi_fd;
    uint8_t *rx_buffer;
    uint8_t *tx_buffer;
    pthread_mutex_t lock;
    pthread_cond_t signal;
	int is_running;
} spi_transfer_t;

uint32_t spi_speed_rxtx = 22000000; // 20 MHz
uint32_t spi_speed_txonly = 40000000; // 40 MHz
uint8_t spi_bits = 8;

void *spi_background_transfer( void *arg ) {
	
	LOGTRACE( "start transfer of %d bytes", DISPLAYBUFFER_SIZE );
	spi_transfer_t *transfer = (spi_transfer_t *)arg;
	
	pthread_mutex_lock(&transfer->lock);
	transfer->is_running = 1;
	pthread_mutex_unlock(&transfer->lock);
	
	static uint8_t* txbuf = NULL;
	static uint8_t* spitxbuf = NULL;
	static uint8_t* spirxbuf = NULL;
	
	// only allocate once and reuse the buffer
	if( txbuf == NULL )
		txbuf = (uint8_t*)malloc( DISPLAYBUFFER_SIZE );
	if( spirxbuf == NULL )
		spirxbuf = (uint8_t*)malloc( CHUNK_SIZE );
	if( spitxbuf == NULL )
		spitxbuf = (uint8_t*)malloc( CHUNK_SIZE );
	memcpy( txbuf, transfer->tx_buffer, DISPLAYBUFFER_SIZE );
	memset( spirxbuf, 0, CHUNK_SIZE );
	memset( spitxbuf, 0, CHUNK_SIZE );
	
	size_t total_received = 0;

	struct spi_ioc_transfer tr = {0};
	tr.speed_hz = spi_speed_txonly;
	tr.bits_per_word = spi_bits;
	tr.delay_usecs = 0;
	tr.len = CHUNK_SIZE;
	tr.rx_buf = (unsigned long)spirxbuf;
	tr.tx_buf = (unsigned long)spitxbuf;
	tr.pad = 0;
	tr.tx_nbits = 0;
	tr.rx_nbits = 0;

	while( total_received < DISPLAYBUFFER_SIZE ) {
		if (transfer->tx_buffer != NULL){
			memcpy( spitxbuf, txbuf + total_received, CHUNK_SIZE );
		}
		if( total_received >= RX_BUFFER_SIZE && total_received < 2 * RX_BUFFER_SIZE )
			tr.speed_hz = spi_speed_rxtx;
		else
			tr.speed_hz = spi_speed_txonly;

		int ret = ioctl( spi_fd, SPI_IOC_MESSAGE( 1 ), &tr );
		if( ret < 0 ) {
			LOGERROR( "spi transfer failed" );
			exit( 1 );
		}
		if( ( transfer->rx_buffer != NULL && total_received >= RX_BUFFER_SIZE ) && ( total_received < 2 * RX_BUFFER_SIZE ) ) {
			memcpy( transfer->rx_buffer + ( total_received - RX_BUFFER_SIZE ), spirxbuf, CHUNK_SIZE );
			pthread_mutex_lock(&transfer->lock);
			pthread_cond_signal(&transfer->signal);
			pthread_mutex_unlock(&transfer->lock);
		}
		total_received += CHUNK_SIZE;
	}
	pthread_mutex_lock(&transfer->lock);
    transfer->is_running = 0;
	pthread_cond_signal(&transfer->signal);
    pthread_mutex_unlock(&transfer->lock);
	;
	LOGTRACE( "transfer complete");
	return NULL;
}

spi_transfer_t *spi_transfer_create(uint8_t* txBuffer, uint8_t* rxBuffer) {
    spi_transfer_t *transfer = (spi_transfer_t*) malloc(sizeof(spi_transfer_t));
    if (!transfer) {
        perror("memory allocation error");
        return NULL;
    }
	
	transfer->rx_buffer = rxBuffer;
	transfer->tx_buffer = txBuffer;
	
	transfer->is_running = 0;
    
    pthread_mutex_init(&transfer->lock, NULL);
    pthread_cond_init(&transfer->signal, NULL);
    
    return transfer;
}


int spi_transfer_start(spi_transfer_t *transfer, pthread_t *thread) {
	pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    int rc = pthread_create(thread, &attr, spi_background_transfer, transfer);
    pthread_attr_destroy(&attr);
    return rc;
}

void spi_wait_for_signal(spi_transfer_t *transfer) {
    pthread_mutex_lock(&transfer->lock);
    pthread_cond_wait(&transfer->signal, &transfer->lock);
    pthread_mutex_unlock(&transfer->lock);
}

void spi_wait_for_thread(spi_transfer_t *transfer) {
    pthread_mutex_lock(&transfer->lock);
	int transfer_running = transfer->is_running;
	if (transfer_running == 1)
		pthread_cond_wait(&transfer->signal, &transfer->lock);
    pthread_mutex_unlock(&transfer->lock);
}

void spi_transfer_destroy(spi_transfer_t *transfer) {
    if (transfer) {
        pthread_mutex_destroy(&transfer->lock);
        pthread_cond_destroy(&transfer->signal);
        free(transfer);
    }
}

typedef struct v1rotations {
	unsigned char firstColor;
	unsigned char numberOfColors;
	unsigned char time;
} v1rotations;

#define MAX_COLOR_ROTATIONS 8

uint32_t updateV1Rotations(v1rotations* rot, rgb24* palette)
{
	uint32_t now = millis();
	static uint32_t nextRot[8]={};
	uint32_t nextRotation = now + 0xff*10;
	rgb24 tmpColor;
	
	for (int i = 0; i < MAX_COLOR_ROTATIONS; i++)
	{
		if (rot[i].firstColor == 255)
		  continue;

		if (now >= nextRot[i])
		{
			memcpy(&tmpColor, &palette[rot[i].firstColor], 3);
			memmove(&palette[rot[i].firstColor], &palette[rot[i].firstColor + 1], (rot[i].numberOfColors - 1) * 3);
			memcpy(&palette[(rot[i].firstColor + rot[i].numberOfColors - 1)], &tmpColor, 3);
			nextRot[i] = now + rot[i].time * 10;
			if (nextRot [i] < nextRotation)
			nextRotation = nextRot[i];
		}
	}
	return nextRotation;
}

 uint16_t* updateDmdV1( uint8_t* frame, rgb24* palette, uint8_t* displayBuffer ) {
	LOGTRACE( "v1: create RGB24 buffer with palette" );
	static uint16_t* scaleBuffer = NULL;
	static uint16_t* serumV1RGB565buffer = NULL;
	
	uint16_t palette565[64]= {};
	
	for (int i = 0; i < 64; i++){
		palette565[i] = ((palette[i].red >> 3) << 11) | ((palette[i].green >> 2) << 5) | (palette[i].blue >> 3);
	}
	
	if( serumV1RGB565buffer == NULL )
		serumV1RGB565buffer = (uint16_t*)malloc( fWidth * fHeight * 2 );
	for( int jj = 0; jj < fHeight; jj++ ) {
		for( int ii = 0; ii < fWidth; ii++ ) {
			serumV1RGB565buffer[(jj *fWidth)+ii] = palette565[frame[(jj *fWidth)+ii]];
		}
	}
	if (deviceType == PIN2DMD_HD){
		// allocate only once and the reuse
		if( scaleBuffer == NULL )
			scaleBuffer = (uint16_t*)malloc( 256 * 64 * 2 );
		scaleHD(256, 64, (uint8_t*) serumV1RGB565buffer, (uint8_t*) scaleBuffer, 2);
		create_FrameFromRGB565HD( 256, 64, scaleBuffer, displayBuffer);
		return scaleBuffer;
	} else {
		displayBuffer = create_FrameFromRGB565( 128, 32, (uint16_t*)serumV1RGB565buffer, displayBuffer );
	}
	return serumV1RGB565buffer;
}

uint16_t* updateDmd( Serum_Frame_Struc* pSerum, int render32, int render64, uint8_t* displayBuffer ) {
	static uint16_t* scaleBuffer = NULL;
	
	if( render32 && pSerum->width32 > 0 && pSerum->width64 == 0 ) {
		LOGTRACE( "v2: render32 & width32=%i width64=%i create_FrameFromRGB565", pSerum->width32, pSerum->width64 );
		if (deviceType == PIN2DMD_HD){
			// allocate only once and the reuse
			if( scaleBuffer == NULL )
				scaleBuffer = (uint16_t*)malloc( 256 * 64 * 2 );
			scaleHD(pSerum->width32 * 2, 64, (uint8_t*) pSerum->frame32, (uint8_t*) scaleBuffer, 2);
			create_FrameFromRGB24HD( pSerum->width32 * 2, 64, (uint8_t*) scaleBuffer, displayBuffer, 1 );
			return scaleBuffer;
		} else {
			displayBuffer = create_FrameFromRGB565( pSerum->width32, 32, pSerum->frame32, displayBuffer );
		} 
	} else if( render64 && pSerum->width64 > 0 && pSerum->width32 == 0 ) {
		LOGTRACE( "v2: render64 & width32=%i width64=%i create_FrameFromRGB565", pSerum->width32, pSerum->width64 );
		if (deviceType == PIN2DMD_XL){
			displayBuffer = create_FrameFromRGB565( pSerum->width64, 64, pSerum->frame64, displayBuffer );
		} else {
			create_FrameFromRGB24HD( pSerum->width64, 64, (uint8_t*)pSerum->frame64, displayBuffer, 1 );
		}
		return pSerum->frame64;
	} else if( pSerum->width32 > 0 && pSerum->width64 > 0 ) {
		if (deviceType == PIN2DMD_HD){
			LOGTRACE( "v2: HD render64: %i, render64:%i & width32=%i width64=%i create_FrameFromRGB565", render32, render64,
					  pSerum->width32, pSerum->width64 );
			create_FrameFromRGB24HD( pSerum->width64, 64, (uint8_t*)pSerum->frame64, displayBuffer, 1 );
			return pSerum->frame64;
		} else {
			displayBuffer = create_FrameFromRGB565( pSerum->width32, 32, pSerum->frame32, displayBuffer );
		}
	}
	return pSerum->frame32;
}

struct termios orig_termios;

void set_nonblock_mode( struct termios* orig_termios ) {
	struct termios new_termios;
	tcgetattr( STDIN_FILENO, orig_termios );
	new_termios = *orig_termios;
	new_termios.c_lflag &= ~( ICANON | ECHO );
	tcsetattr( STDIN_FILENO, TCSANOW, &new_termios );
	fcntl( STDIN_FILENO, F_SETFL, O_NONBLOCK );
}

// Restore terminal to original settings
void restore_mode( struct termios* orig_termios ) { tcsetattr( STDIN_FILENO, TCSANOW, orig_termios ); }

// Returns the character pressed, or -1 if none
int nonblock_getchar() {
	unsigned char ch;
	if( read( STDIN_FILENO, &ch, 1 ) == 1 )
		return ch;
	return -1;
}

void restore() { restore_mode( &orig_termios ); }

static struct option long_options[] = {
    { "help", no_argument, 0, '?' },
    { "dump", required_argument, 0, 'd' },
 	{ "reset",  no_argument, 0, 'r' },
    { "screen", required_argument, 0, 's' },
	{ "monochrome", required_argument, 0, 'o' },
    { "log-level", required_argument, 0, 'l' },
    { "read-file", required_argument, 0, 'f' },
    { "ignore-unknown-frames-timeout", required_argument, 0, 'i' },
    { "maximum-unknown-frames-to-skip", required_argument, 0, 'm' },

    { 0, 0, 0, 0 } // End marker
};

void usage() {
	printf( "Usage: spi-serum [options] <altcolor-path> <rom-name>\n" );
	printf( "Options:\n" );
	printf( "  -d <dump>\t\t\t\tDump input frames to give path\n" );
	printf( "  -s <screen>\t\t\t\tdisplay colored frames on screen (mode 0-3)\n" );
	printf( "  -o <monochrome>\t\t\tdisplay monochrome frames on screen (mode 0-3)\n" );
	printf( "  -f <read-file>\t\t\tRead frames from given file instead of SPI input\n" );
	printf( "  -r <reset>\t\t\t\tReset PIN2DMD at startup\n" );
	printf( "  -i <IgnoreUnknownFramesTimeout>\tSet ignore unknown frames timeout (ms). default dont set\n" );
	printf( "  -m <MaximumUnknownFramesToSkip>\tSet maximum unknown frames to skip. default dont set\n" );
	printf( "  -l <loglevel>\t\t\t\tSet log level (0-5)\n" );
}

int main( int argc, char** argv ) {
	
	GAMMA_TABLE = lumConvTab_6bit;
	
	uint8_t* rxbuffer;      // buffer for receiving dmd frame data
	uint8_t* lastrxbuffer;  // buffer for receiving dmd frame data
	uint8_t* displayBuffer; // buffer for sending display frame data
	uint8_t* serumBuffer;   // buffer for serum input data to colorize

	int flags = FLAG_REQUEST_32P_FRAMES; // default request 32P frames from serum

	signal(SIGTERM, InterruptHandler);
  	signal(SIGINT, InterruptHandler);

	setLogDevice( LOG_DEVICE_STDOUT );
	
	set_nonblock_mode( &orig_termios );
	atexit( restore );
	if( argc < 3 ) {
		usage();
		exit( 1 );
	}

	int opt = 0;
	int longOptIndex = 0;
	int setIgnoreUnknownFramesTimeout = -1;
	int setMaximumUnknownFramesToSkip = -1;
	char fileName [35];
	char dumpPath[1024] = {};
	char dumpPathRaw [1024] = {};
	uint32_t tick = 0;
	bool monoScreen = false;
	bool coloredScreen = false;
	bool withReset = false;
	int mode = 0;
	
	frame_reader_t* frame_reader = (frame_reader_t*)NULL;

	while( ( opt = getopt_long( argc, argv, "d:rl:f:i:m:s:o:?", long_options, &longOptIndex ) ) != -1 ) {
		switch( opt ) {
		case 'i':
			setIgnoreUnknownFramesTimeout = atoi( optarg );
			break;
		case 'd':
			strcpy(dumpPath, optarg);
			break;
		case 's':
			coloredScreen = true;
			monoScreen = false;
			mode = atoi( optarg );
			break;
		case 'o':
			monoScreen = true;
			coloredScreen = false;
			mode = atoi( optarg );
			break;
		case 'm':
			setMaximumUnknownFramesToSkip = atoi( optarg );
			break;
		case 'l':
			setLogLevel( atoi( optarg ) );
			break;
		case 'r':
			withReset = true;
			break;
		case 'f': {
			frame_reader = (frame_reader_t*)malloc( sizeof( frame_reader_t ) );
			frame_reader_init( frame_reader, optarg );
		}
		    break;
		case '?':
			usage();
			exit( 0 );
			break;
		default:
			LOGERROR( "unknown option: %c", opt );
			exit( 1 );
		}
	}

	if( argc - optind < 2 ) {
		LOGERROR( "not enough arguments provided" );
		usage();
		exit( 1 );
	}

	init( SPI_EXTERNAL_RGB, withReset );
	
	if (planesize == 1536) {
		fWidth = 192; fHeight = 64;
	} else if (planesize == 2048){
		fWidth = 256; fHeight = 64;
	}
	
	int frame_size = fWidth * fHeight;
	
	if (dumpPath[0] != 0x00) {
		struct timespec next_time;	
		struct tm tm;
		next_time.tv_sec = time(NULL);
		localtime_r(&next_time.tv_sec, &tm);
		strftime(fileName, sizeof(fileName), "/%d%m%y_%H%M%S_pin2dmd_dump", &tm);
		strcat(dumpPath,fileName);
		strcpy(dumpPathRaw, dumpPath);
		strcat(dumpPath, ".txt");
		strcat(dumpPathRaw, ".raw");
		dump_file_init(dumpPath, dumpPathRaw);
	}
	
	rxbuffer = (uint8_t*)malloc( RX_BUFFER_SIZE );
	lastrxbuffer = (uint8_t*)malloc( RX_BUFFER_SIZE );
	displayBuffer = (uint8_t*)malloc( DISPLAYBUFFER_SIZE );
	serumBuffer = (uint8_t*)malloc( frame_size );

	const char* path = (const char*)argv[optind];
	const char* rom = (const char*)argv[optind + 1];

	Serum_SetLogCallback( serumLogCallback, NULL );

	// TODO maybe set other flags here
	LOGDEBUG( "start loading serum file %s", rom );
	
	if (deviceType == PIN2DMD_HD){
		flags = FLAG_REQUEST_64P_FRAMES | FLAG_REQUEST_32P_FRAMES;
		LOGDEBUG( "Serum HD flags set");
	} else if (deviceType == PIN2DMD_XL){
		LOGDEBUG( "Serum XL flags set");
		flags = FLAG_REQUEST_64P_FRAMES;
	}
	
	Serum_Frame_Struc* pSerum = Serum_Load( path, rom, flags );
	if( !pSerum ) {
		LOGERROR( "failed to load Serum: path=%s, rom=%s", path, rom );
		Serum_Dispose();
		exit( 1 );
	}
	LOGDEBUG( "Serum Version: %i", pSerum->SerumVersion );
	LOGDEBUG( "Serum nocolors: %i", pSerum->nocolors );
	LOGDEBUG( "Serum ntriggers: %i", pSerum->ntriggers );

	if( setIgnoreUnknownFramesTimeout != -1 )
		Serum_SetIgnoreUnknownFramesTimeout( setIgnoreUnknownFramesTimeout );
	if( setMaximumUnknownFramesToSkip != -1 )
		Serum_SetMaximumUnknownFramesToSkip( setMaximumUnknownFramesToSkip );
	if (defaultPalette > 0) {
		LOGDEBUG( "Setting default palette to %d" ,defaultPalette);
		uint8_t pin2dmdColors[8][3] = {{255,0,0}, //red
						{0,255,0}, //green
						{0,0,255}, //blue
						{255,0,255}, //purple
						{0,255,255}, //cyan
						{255,255,0}, //yellow
						{255,255,255}, //grey
						{255,135,0} //orange
						};
		uint8_t palette[48] = {};
		uint8_t red = pin2dmdColors[defaultPalette-1][0] / 15;
		uint8_t green = pin2dmdColors[defaultPalette-1][1] / 15;
		uint8_t blue = pin2dmdColors[defaultPalette-1][2] / 15;
		for (int i = 0; i < 16; i++){
			palette[i*3] = red * i;
			palette[(i*3)+1] = green * i;
			palette[(i*3)+2] = blue * i;
		}
		if(pSerum->nocolors == 4){		
			memcpy(palette+3,palette+15,3);
			memcpy(palette+6,palette+30,3);
			memcpy(palette+9,palette+45,3);
		}
		Serum_SetStandardPalette(palette, 4);	
	}
	
	uint32_t nextRotation = 0; // timestamp in millis for next color rotation or 0 if none
	uint32_t result;
	int skipFrames = 0;

	LOGDEBUG( "starting main loop" );
	frame_t frame;
	uint32_t frame_time = 0;
	if (frame_reader){
		frame.data = (uint8_t*) malloc(dump_width*dump_height);
		frame_reader_read_next( frame_reader, &frame, 0 );
	}
	
	bool displayUpdate = true;
	bool newFrame = false;
	bool use_threading = false;
	rgb24* v1palette = NULL;
	
	if (deviceType == PIN2DMD_HD || deviceType == PIN2DMD_XL)
		use_threading = true;
	
	spi_transfer_t *transfer = NULL;
	
	if (use_threading) {
		LOGDEBUG( "create thread for HD spi transfer" );
		transfer = spi_transfer_create(displayBuffer, rxbuffer);
		if (!transfer) {
			LOGERROR( "spi transfer init failed");
			return 1;
		}
	}
	
	pthread_t spi_thread;
	
	struct fb_var_screeninfo vinfo;
	int fb_fd;
	uint16_t* rgb565buffer = NULL;
	uint16_t* rgb565MonoBuffer = NULL;
	if (monoScreen)
		rgb565MonoBuffer = (uint16_t*)malloc( fWidth * fHeight * 2 );
	
	if(monoScreen || coloredScreen){
		fb_fd = fb_init(&vinfo);	
		fb_clear(fb_fd, vinfo);
	}
	
	while( !interrupt_received ) {
		uint32_t now = millis();
		if( frame_reader ) {
			int c = nonblock_getchar();
			if( c == 'd' )
				skipFrames += 100;
			if(now > nextRotation > 0 && nextRotation != 0 ) {
				if( pSerum->SerumVersion == SERUM_V1 ) {
					displayUpdate = true;
					rgb565buffer = updateDmdV1( pSerum->frame, v1palette, displayBuffer );
					nextRotation = updateV1Rotations((v1rotations*)pSerum->rotations, v1palette);
				} else if ( pSerum->SerumVersion == SERUM_V2 ) {
					uint32_t result = Serum_Rotate();
					displayUpdate = true;
					rgb565buffer = updateDmd( pSerum, flags & FLAG_REQUEST_32P_FRAMES, flags & FLAG_REQUEST_64P_FRAMES, displayBuffer );
					if( result > 0 && ( ( result & 0xffff ) < 2048 ) ) {
						nextRotation = now + ( result & 0xffff );
					} else {
						nextRotation = 0;
					}
				}
			}
			if(displayUpdate) {
				if (use_threading) {
					spi_wait_for_thread(transfer);
					if (spi_transfer_start(transfer, &spi_thread) != 0) {
						LOGERROR ( "spi thread could not be started");
						spi_transfer_destroy(transfer);
						return 1;
					}
					spi_wait_for_signal(transfer);
				} else {
					transferSpi( displayBuffer, rxbuffer );
				}
				if(rgb565buffer != NULL && coloredScreen) {
					LOGTRACE("colored display on framebuffer");
					if (deviceType == PIN2DMD_HD){
						fb_displayRGB565(fb_fd, vinfo, rgb565buffer, 256, 64, mode);
					} else if (deviceType == PIN2DMD_XL){
						fb_displayRGB565(fb_fd, vinfo, rgb565buffer, 192, 64, mode);
					} else {
						fb_displayRGB565(fb_fd, vinfo, rgb565buffer, 128, 32, mode);
					}
				}
				displayUpdate = false;
			}
			if( frame_reader_has_more( frame_reader ) ) {
				if( now < frame_time ) {
					// not yet time for next frame
					if( nextRotation )
						continue;
					goto colorize;
				}
				LOGTRACE( "frame reader has more frames" );
				if( frame_reader_read_next( frame_reader, &frame, skipFrames ) != 0 ) {
					LOGERROR( "frame reader failed to read next frame" );
					break;
				} else {
					frame_time = millis() + frame.delay;
					if( skipFrames ) {
						skipFrames = 0;
					}
					LOGTRACE( "read frame. now: 0x%x", now );
					LOGTRACE( "frame time: 0x%x", frame_time );
					memcpy( serumBuffer, frame.data, frame_size );
					newFrame = true;
				}
				if (monoScreen){
					LOGTRACE("display monochrome on framebuffer");
					uint8_t shades4[4] = { 0, 1, 4, 15 };
					for( int jj = 0; jj < fHeight; jj++ ) {
						for( int ii = 0; ii < fWidth; ii++ ) {
							if( deviceMode == SAM | deviceMode == Spike | deviceMode == Gottlieb1 | deviceMode == HomePin )
								rgb565MonoBuffer[(jj *fWidth)+ii] = palette565[serumBuffer[(jj *fWidth)+ii]];
							else
								rgb565MonoBuffer[(jj *fWidth)+ii] = palette565[shades4[serumBuffer[(jj *fWidth)+ii]]];
						}
					}
					
					fb_displayRGB565(fb_fd, vinfo, rgb565MonoBuffer, fWidth, fHeight, mode);
				}
			} else {
				LOGTRACE( "frame reader reached end of frames, rewinding" );
				frame_reader_rewind( frame_reader );
				frame_reader_read_next( frame_reader, &frame, 0 );
			}
		} else {

			gpiod_line_request_set_value(gpio2_request, GPIO2, GPIOD_LINE_VALUE_ACTIVE);
			if (gpiod_line_request_get_value(gpio1_request, GPIO1) == GPIOD_LINE_VALUE_INACTIVE) 
				newFrame = true;
			if (newFrame || displayUpdate){
				if (use_threading) {
					spi_wait_for_thread(transfer);
					if (spi_transfer_start(transfer, &spi_thread) != 0) {
						LOGERROR ( "spi thread could not be started");
						spi_transfer_destroy(transfer);
						return 1;
					}
					spi_wait_for_signal(transfer);
				} else {
					transferSpi( displayBuffer, rxbuffer );
				}
				LOGTRACE( "spi rx buffer received");
				tick = millis();
				if(rgb565buffer != NULL && coloredScreen) {
					LOGTRACE("display colored on framebuffer");
					if (deviceType == PIN2DMD_HD){
						fb_displayRGB565(fb_fd, vinfo, rgb565buffer, 256, 64, mode);
					} else if (deviceType == PIN2DMD_XL){
						fb_displayRGB565(fb_fd, vinfo, rgb565buffer, 192, 64, mode);
					} else {
						fb_displayRGB565(fb_fd, vinfo, rgb565buffer, 128, 32, mode);
					}
				}
				displayUpdate = false;
			}
			if( now >= nextRotation && nextRotation != 0 ) {
				if( pSerum->SerumVersion == SERUM_V1 ) {
					displayUpdate = true;
					rgb565buffer = updateDmdV1( pSerum->frame, v1palette, displayBuffer );
					nextRotation = updateV1Rotations((v1rotations*)pSerum->rotations, v1palette);
				} else if ( pSerum->SerumVersion == SERUM_V2 ) {
					uint32_t result = Serum_Rotate();
					displayUpdate = true;
					rgb565buffer = updateDmd( pSerum, flags & FLAG_REQUEST_32P_FRAMES, flags & FLAG_REQUEST_64P_FRAMES, displayBuffer );
					if( result > 0 && ( ( result & 0xffff ) < 2048 ) ) {
						nextRotation = now + ( result & 0xffff );
					} else {
						nextRotation = 0;
					}
				}
			} 
			if (newFrame){
				gpiod_line_request_set_value(gpio2_request, GPIO2, GPIOD_LINE_VALUE_INACTIVE);
					create_FrameBuffer( fWidth, fHeight, deviceMode, rxbuffer, (uint8_t*)serumBuffer );	
				if (dumpPath[0] != 0x00)
					dump_file(dumpPath, dumpPathRaw, tick, serumBuffer, rxbuffer);
				if (monoScreen){
					LOGTRACE("display monochrome on framebuffer");
					create_FrameBuffer( fWidth, fHeight, deviceMode, rxbuffer, (uint8_t*) rgb565MonoBuffer,(uint8_t*) palette565, true);
					fb_displayRGB565(fb_fd, vinfo, rgb565MonoBuffer, fWidth, fHeight, mode);
				}
			}
		}
	colorize:
		// colorize with serum
		if (newFrame){
			newFrame = false;
			result = Serum_Colorize( serumBuffer );
			if( result == IDENTIFY_NO_FRAME ) {
				LOGTRACE( "Serum: no frame detected" );
				continue; // if no new frame detected
			} else if( result == 0 ) { // if new frame with no rotation detected
				LOGTRACE( "Serum: new frame detected, no rotation" );
				if( pSerum->SerumVersion == SERUM_V1 ) {
					displayUpdate = true;
					rgb565buffer = updateDmdV1( pSerum->frame, (rgb24*)pSerum->palette, displayBuffer );
				} else if( pSerum->SerumVersion == SERUM_V2 ) {
					displayUpdate = true;
					rgb565buffer = updateDmd( pSerum, flags & FLAG_REQUEST_32P_FRAMES, flags & FLAG_REQUEST_64P_FRAMES, displayBuffer );
				} else {
					LOGERROR( "unknown Serum version: %d", pSerum->SerumVersion );
				}
				nextRotation = 0;
			} else if( result > 0 && ( ( result & 0xffff ) < 2048 ) ) {
				if( pSerum->SerumVersion == SERUM_V1 ) {
					if (v1palette == NULL)
						v1palette = (rgb24*)malloc( 64 * 3 );
					memcpy(v1palette, pSerum->palette, 64 * 3);
					nextRotation = updateV1Rotations((v1rotations*)pSerum->rotations, v1palette);
					displayUpdate = true;
					rgb565buffer = updateDmdV1( pSerum->frame, (rgb24*)pSerum->palette, displayBuffer );
				} else if( pSerum->SerumVersion == SERUM_V2 ) {
					nextRotation = now + ( result & 0xffff );
					LOGTRACE( "Serum: new frame detected, next rotation in %d ms", ( result & 0xffff ) );
					displayUpdate = true;
					rgb565buffer = updateDmd( pSerum, flags & FLAG_REQUEST_32P_FRAMES, flags & FLAG_REQUEST_64P_FRAMES, displayBuffer );
				} else {
					LOGERROR( "unknown Serum version: %d", pSerum->SerumVersion );
				}
			} 
		}

	} // end main loop
	
	if(use_threading)
		spi_transfer_destroy(transfer);
	Serum_Dispose();
	free( serumBuffer );
	free( displayBuffer );
	free( rxbuffer );

	return 0;
}
