/*
19.04.2016 DC2PD: add code for bandpass and antenna switching via I2C.
22.08.2016 DL4AOI: add code for TX level switching via I2C.
22.08.2016 DL4AOI: output first four open collector outputs to the pins DIO4_P - DIO7_P of the extension connector E1.
02.09.2016 ON3VNA: add code for TX level switching via DS1803-10 (I2C).
21.09.2016 DC2PD: add code for controlling AD8331 VGA with MCP4725 DAC (I2C).
02.10.2016 DL9LJ: add code for controlling ICOM IC-735 (UART).
03.12.2016 KA6S: add CW keyer code.
16.08.2017 G8NJJ: add code for controlling G8NJJ Arduino sketch (I2C).
*/

#include <stdio.h>
#include <errno.h>
#include <stdlib.h>
#include <limits.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <termios.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <net/if.h>

#define I2C_SLAVE       0x0703 /* Use this slave address */
#define I2C_SLAVE_FORCE 0x0706 /* Use this slave address, even if it
                                  is already in use by a driver! */
#define PCF8574_SWITCH		0x27
#define PCF8574_FRONTEND	0x26
#define PCF8574A_BPF0		0x3F
#define PCF8574A_BPF1		0x3E
#define PCF8574A_LPF		0x3D

int i2c_pcf8574_SWITCH = 0;
int i2c_pcf8574_FRONTEND = 0;
int i2c_pcf8574a_BPF0 = 0;
int i2c_pcf8574a_BPF1 = 0;
int i2c_pcf8574a_LPF = 0;

	
#define ADDR_PENE 0x20 /* PCA9555 address 0 */
#define ADDR_ALEX 0x21 /* PCA9555 address 1 */
#define ADDR_LEVEL 0x22 /* PCA9555 address 2 */
#define ADDR_MISC 0x23 /* PCA9555 address 3 */
#define ADDR_DRIVE 0x28 /* DS1803 address 0 */
#define ADDR_CODEC 0x1A /* WM8731 or TLV320AIC23B address 0 */
#define ADDR_DAC0 0x60 /* MCP4725 address 0 */
#define ADDR_DAC1 0x61 /* MCP4725 address 1 */
#define ADDR_ARDUINO 0x40 /* G8NJJ Arduino sketch */
#define ADDR_NUCLEO 0x55 /* NUCLEO-G071RB */

volatile uint32_t *rx_freq, *tx_freq, *alex, *dac_freq;
volatile uint16_t *rx_rate, *rx_cntr, *tx_cntr, *dac_cntr, *adc_cntr;
volatile int16_t *tx_level, *dac_level;
volatile uint8_t *gpio_in, *gpio_out, *rx_rst, *tx_rst, *lo_rst;
volatile uint32_t *fifo, *codec, *xadc;

const uint32_t freq_min = 0;
const uint32_t freq_max = 61440000;

int receivers = 1;
int rate = 0;

int sock_ep2;
struct sockaddr_in addr_ep6;

int enable_thread = 0;
int active_thread = 0;

void process_ep2(uint8_t *frame);
void *handler_ep6(void *arg);
void *handler_keyer(void *arg);

/* variables to handle I2C devices */
int i2c_fd;

uint8_t log_table_lookup[256]; /* lookup table from linear scale to
                                  6 bit / 0.5 dB attenuation */

uint8_t i2c_boost_data = 0;

uint8_t dac_level_data = 0;

uint8_t cw_int_data = 0;
uint8_t rx_att_data = 0;
uint8_t rx_preamp_data = 0;
uint8_t rxtx_antenna = 0;
uint8_t rx_split_antenna = 0;
uint8_t tx_mux_data = 0;
uint8_t tx_eer_data = 0;
uint8_t tx_mox_data = 0;
uint8_t tx_mox		= 0;


uint16_t cw_hang = 0;
uint8_t cw_reversed = 0;
uint8_t cw_speed = 25;
uint8_t cw_mode = 0;
uint8_t cw_weight = 50;
uint8_t cw_spacing = 0;
uint8_t cw_delay = 0;
uint8_t cw_ptt = 0;

int cw_memory[2] = { 0, 0 };
int cw_ptt_delay = 0;

uint16_t rx_sync_data = 0;


uint32_t freq_data[3] = { 0, 0, 0 };

ssize_t i2c_write_addr_data8(int fd, uint8_t addr, uint8_t data)
{
	uint8_t buffer[2];
	buffer[0] = addr;
	buffer[1] = data;
	return write(fd, buffer, 2);
}

ssize_t i2c_write_addr_data16(int fd, uint8_t addr, uint16_t data)
{
	uint8_t buffer[3];
	buffer[0] = addr;
	buffer[1] = data;
	buffer[2] = data >> 8;
	return write(fd, buffer, 3);
}

ssize_t i2c_write_addr_data24(int fd, uint8_t addr, uint32_t data)
{
	uint8_t buffer[4];
	buffer[0] = addr;
	buffer[1] = data;
	buffer[2] = data >> 8;
	buffer[3] = data >> 16;
	return write(fd, buffer, 4);
}

ssize_t i2c_write_data16(int fd, uint16_t data)
{
	uint8_t buffer[2];
	buffer[0] = data >> 8;
	buffer[1] = data;
	return write(fd, buffer, 2);
}

ssize_t i2c_write_data40(int fd, uint32_t low, uint32_t high)
{
	uint32_t buffer[2];
	buffer[0] = low;
	buffer[1] = high;
	return write(fd, buffer, 5);
}

/* calculate lookup table from drive scale value to 0.5 dB attenuation units */
void calc_log_lookup()
{
	int index;
	float value;
	uint8_t att;

	log_table_lookup[0] = 63; /* max att if no drive */
	for (index = 1; index < 256; ++index)
	{
		value = -40.0 * log10((float)index / 255.0);
		if (value > 63.0)
		{
			att = 63;
		}
		else
		{
			att = (uint8_t)value;
		}
		log_table_lookup[index] = att;
	}
}

static inline int lower_bound(int *array, int size, int value)
{
	int i = 0, j = size, k;
	while (i < j)
	{
		k = i + (j - i) / 2;
		if (value > array[k]) i = k + 1;
		else j = k;
	}
	return i;
}


int uart_fd;
int8_t icom_band_data = -1;

void icom_write(uint32_t freq,int update, int frontend_switch)
{
	uint8_t band;//                160    80     60    40    30    20    17    15    12   10     6
	//uint8_t pcf8574_switch[11] = { 0x1E, 0x18, 0x1E, 0x18, 0x1E, 0x18, 0x1E, 0x18, 0x1E, 0x18, 0x18}; // preamp-switch
	uint8_t pcf8574_switch[11] = { 0x06, 0x00, 0x06, 0x00, 0x06, 0x00, 0x06, 0x00, 0x06, 0x00, 0x00}; // preamp-switch
	uint8_t pcf8574a_0_bpf0[11] = { 0x00, 0x01, 0x00, 0x20, 0x00, 0x02, 0x00, 0x04, 0x00, 0x08, 0x10 };
	uint8_t pcf8574a_0_bpf1[11] = { 0x01, 0x00, 0x20, 0x00, 0x02, 0x00, 0x04, 0x00, 0x08, 0x00, 0x00 };
	
	uint8_t pcf8574a_0_lpf[11] = { 0x01, 0x01, 0x20, 0x20, 0x02, 0x02, 0x04, 0x04, 0x08, 0x08, 0x10 };

	if (freq < 2000000) band = 0x00; /* 160m */
	else if (freq < 4000000) band = 0x01; /*  80m */
	else if (freq < 6000000) band = 0x02; /*  60m */
	else if (freq < 8000000) band = 0x03; /*  40m */
	else if (freq < 11000000) band = 0x04; /*  30m */
	else if (freq < 15000000) band = 0x05; /*  20m */
	else if (freq < 20000000) band = 0x06; /*  17m */
	else if (freq < 22000000) band = 0x07; /*  15m */
	else if (freq < 26000000) band = 0x08; /*  12m */
	else if (freq < 30000000) band = 0x09; /*  10m */
	else if (freq < 55000000) band = 0x0A; /*  6m */
	else band = 0x09; /*  10m */

	//printf("\nI2C:\n");
	if (icom_band_data != band || update) // 
	{
		printf("\nI2C:\nFreq %d, band %0x\n", freq, band);
		icom_band_data = band;
		frontend_switch = 1;
		if (i2c_pcf8574a_BPF1) // pream-switch
		{
			//if (ioctl(i2c_fd, I2C_SLAVE_FORCE, PCF8574A_BPF1) >= 0)
			if (ioctl(i2c_fd, I2C_SLAVE, PCF8574A_BPF1) >= 0)
			{
				/* set all pins to low */
				if (i2c_write_addr_data8(i2c_fd, PCF8574A_BPF1, pcf8574a_0_bpf1[band]) > 0)
				{
					i2c_pcf8574a_BPF1 = 1;
					printf("Write PCF8574A_BPF0 %x\n", pcf8574a_0_bpf1[band]);
				}
			}
		}
		if (i2c_pcf8574a_BPF0) // pream-switch
		{
			//if (ioctl(i2c_fd, I2C_SLAVE_FORCE, PCF8574A_BPF0) >= 0)
			if (ioctl(i2c_fd, I2C_SLAVE, PCF8574A_BPF0) >= 0)
			{
				/* set all pins to low */
				if (i2c_write_addr_data8(i2c_fd, PCF8574A_BPF0, pcf8574a_0_bpf0[band]) > 0)
				{
					i2c_pcf8574a_BPF0 = 1;
					printf("Write PCF8574A_BPF0 %x\n", pcf8574a_0_bpf0[band]);
				}
			}
		}
		if (i2c_pcf8574a_LPF)
		{
			//if (ioctl(i2c_fd, I2C_SLAVE_FORCE, PCF8574A_LPF) >= 0)
			if (ioctl(i2c_fd, I2C_SLAVE, PCF8574A_LPF) >= 0)
			{
				/* set all pins to low */
				if (i2c_write_addr_data8(i2c_fd, PCF8574A_LPF, tx_mox ? pcf8574a_0_lpf[band] | 0x80: pcf8574a_0_lpf[band]) > 0)
				{
					i2c_pcf8574a_LPF = 1;
					printf("Write pcf8574a_0_lpf %x\n", pcf8574a_0_lpf[band]);
				}
			}
		}
	}
	
	if (frontend_switch)
	{
		if (i2c_pcf8574_SWITCH)
		{
			//if (ioctl(i2c_fd, I2C_SLAVE_FORCE, PCF8574_SWITCH) >= 0)
			if (ioctl(i2c_fd, I2C_SLAVE, PCF8574_SWITCH) >= 0)
			{
				/* set all pins to low */
				if (i2c_write_addr_data8(i2c_fd, PCF8574_SWITCH, rx_preamp_data ? pcf8574_switch[band] | 0x18 : pcf8574_switch[band]) > 0) //
				{
					i2c_pcf8574_SWITCH = 1;
					printf("Write PCF8574_SWITCH %x\n", pcf8574_switch[band]);
				}
			}
		}	
	}
	if (i2c_pcf8574_FRONTEND)
	{
		if (ioctl(i2c_fd, I2C_SLAVE, PCF8574_FRONTEND) >= 0)
		{
			uint8_t command = 0;
			int db = 0;
			
			if (rxtx_antenna)
			{
				command |= 0x02;
			}
			
			if (rx_split_antenna && !rxtx_antenna)
			{
				command |= 0x04;	
				command |= 0x10;	
				command |= 0x08;	
			}
			
			if (rx_att_data)
			{
				
				if (rx_att_data & 0x01)
				{	
					command |= 0x80; 
					db += 3;
				}
				if (rx_att_data & 0x02)
				{
					command |= 0x40;
					db += 6;
				}
				if (rx_att_data & 0x04)
				{
					command |= 0x01;
					db += 12;
				}
				if (rx_att_data & 0x08)
				{
					command |= 0x20;
					db += 24;
				}
			}
			/* set all pins to low */
			if (i2c_write_addr_data8(i2c_fd, PCF8574_FRONTEND, command) > 0) //
			{
				i2c_pcf8574_FRONTEND = 1;
				printf("Write PCF8574_FRONTEND %x %d db\n", command, db);
			}
		}
		
	}
}

/* 
 * Drop-in replacement for memcpy when reading from a volatile FPGA FIFO.
 * Prevents glibc's NEON/burst optimizations by forcing individual 32-bit reads.
 * Note: size_bytes MUST be a multiple of 4, and dest MUST be 32-bit aligned.
 */
static inline void memcpy_from_fifo(void *dest, volatile uint32_t *src, size_t size_bytes)
{
	uint32_t *d = (uint32_t *)dest;
	size_t words = size_bytes / 4;
    
	for (size_t i = 0; i < words; i++) {
		d[i] = src[i];
	}
}

int main(int argc, char *argv[])
{
	int fd, i, j, size;
	struct sched_param param;
	pthread_attr_t attr;
	pthread_t thread;
	volatile void *cfg, *sts;
	volatile int32_t *tx_ramp;
	volatile uint16_t *tx_size, *dac_size;
	volatile int16_t *ps_level, *dac_ramp;
	volatile uint8_t *rx_sel, *tx_sel;
	float scale, ramp[1024], a[4] = { 0.35875, 0.48829, 0.14128, 0.01168 };
	uint8_t reply[11] = { 0xef, 0xfe, 2, 0, 0, 0, 0, 0, 0, 32, 1 };
	uint8_t id[4] = { 0xef, 0xfe, 1, 6 };
	uint32_t code;
	uint16_t data;
	struct termios tty;
	struct ifreq hwaddr;
	struct sockaddr_in addr_ep2, addr_from[10];
	uint8_t buffer[8][1032];
	struct iovec iovec[8][1];
	struct mmsghdr datagram[8];
	struct timeval tv;
	struct timespec ts;
	int yes = 1;
	char *end;
	uint8_t chan = 0;
	long number;

	for (i = 0; i < 6; ++i)
	{
		errno = 0;
		number = (argc == 7) ? strtol(argv[i + 1], &end, 10) : -1;
		if (errno != 0 || end == argv[i + 1] || number < 1 || number > 2)
		{
			fprintf(stderr, "Usage: sdr-transceiver-hpsdr 1|2 1|2 1|2 1|2 1|2 1|2\n");
			return EXIT_FAILURE;
		}
		chan |= (number - 1) << i;
	}

	if ((fd = open("/dev/mem", O_RDWR)) < 0)
	{
		perror("open");
		return EXIT_FAILURE;
	}

	if ((uart_fd = open("/dev/ttyPS1", O_RDWR | O_NOCTTY | O_NDELAY)) >= 0)
	{
		tcgetattr(uart_fd, &tty);
		cfsetspeed(&tty, (speed_t)B1200);
		cfmakeraw(&tty);
		tty.c_cflag &= ~(CSTOPB | CRTSCTS);
		tty.c_cflag |= CLOCAL | CREAD;
		tcflush(uart_fd, TCIFLUSH);
		tcsetattr(uart_fd, TCSANOW, &tty);
	}
	
	printf("\nCheck I2C\n");
	if ((i2c_fd = open("/dev/i2c-0", O_RDWR)) >= 0)
	{
		if (ioctl(i2c_fd, I2C_SLAVE_FORCE, PCF8574_SWITCH) >= 0)
		{
			/* set all pins to low */
			if (i2c_write_addr_data8(i2c_fd, PCF8574_SWITCH, 0) > 0)
			{
				i2c_pcf8574_SWITCH = 1;
				printf("found PCF8574_SWITCH\n");
			}
		}
		if (ioctl(i2c_fd, I2C_SLAVE_FORCE, PCF8574_FRONTEND) >= 0)
		{
			/* set all pins to low */
			if (i2c_write_addr_data8(i2c_fd, PCF8574_FRONTEND, 0) > 0)
			{
				i2c_pcf8574_FRONTEND = 1;
				printf("found PCF8574_FRONTEND\n");
			}
		}		
		if (ioctl(i2c_fd, I2C_SLAVE, PCF8574A_BPF0) >= 0)
		{
			/* set all pins to low */
			if (i2c_write_addr_data8(i2c_fd, PCF8574A_BPF0, 0x00) > 0)
			{
				i2c_pcf8574a_BPF0 = 1;
				printf("found PCF8574A_BPF0\n");
			}
		}
		if (ioctl(i2c_fd, I2C_SLAVE_FORCE, PCF8574A_BPF1) >= 0)
		{
			/* set all pins to low */
			if (i2c_write_addr_data8(i2c_fd, PCF8574A_BPF1, 0x00) > 0)
			{
				i2c_pcf8574a_BPF1 = 1;
				printf("found PCF8574A_BPF1\n");
			}
		}
		if (ioctl(i2c_fd, I2C_SLAVE_FORCE, PCF8574A_LPF) >= 0)
		{
			/* set all pins to low */
			if (i2c_write_addr_data8(i2c_fd, PCF8574A_LPF, 0x00) > 0)
			{
				i2c_pcf8574a_LPF = 1;
				printf("found PCF8574A_LPF\n");
			}
		}
	}

	cfg = mmap(NULL, sysconf(_SC_PAGESIZE), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0x40000000);
	sts = mmap(NULL, sysconf(_SC_PAGESIZE), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0x41000000);
	fifo = mmap(NULL, 8*sysconf(_SC_PAGESIZE), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0x42000000);
	codec = mmap(NULL, 2*sysconf(_SC_PAGESIZE), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0x43000000);
	xadc = mmap(NULL, sysconf(_SC_PAGESIZE), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0x44000000);
	alex = mmap(NULL, sysconf(_SC_PAGESIZE), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0x45000000);
	tx_ramp = mmap(NULL, sysconf(_SC_PAGESIZE), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0x46000000);
	dac_ramp = mmap(NULL, sysconf(_SC_PAGESIZE), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0x47000000);

	rx_rst = (uint8_t *)(cfg + 0);
	lo_rst = (uint8_t *)(cfg + 1);
	tx_rst = (uint8_t *)(cfg + 2);
	gpio_out = (uint8_t *)(cfg + 3);

	rx_rate = (uint16_t *)(cfg + 4);

	rx_sel = (uint8_t *)(cfg + 6);

	rx_freq = (uint32_t *)(cfg + 8);

	tx_freq = (uint32_t *)(cfg + 20);
	tx_size = (uint16_t *)(cfg + 24);
	tx_level = (int16_t *)(cfg + 26);
	ps_level = (int16_t *)(cfg + 28);

	tx_sel = (uint8_t *)(cfg + 30);

	dac_freq = (uint32_t *)(cfg + 32);
	dac_size = (uint16_t *)(cfg + 36);
	dac_level = (int16_t *)(cfg + 38);

	rx_cntr = (uint16_t *)(sts + 0);
	tx_cntr = (uint16_t *)(sts + 2);
	dac_cntr = (uint16_t *)(sts + 4);
	adc_cntr = (uint16_t *)(sts + 6);
	gpio_in = (uint8_t *)(sts + 8);

	/* set rx and tx selectors */
	*rx_sel = chan & 15;
	*tx_sel = (chan >> 4) & 3;

	/* set all GPIO pins to low */
	*gpio_out = 0;

	/* set default rx phase increment */
	rx_freq[0] = (uint32_t)floor(600000 / 122.88e6 * (1 << 30) + 0.5);
	rx_freq[1] = (uint32_t)floor(600000 / 122.88e6 * (1 << 30) + 0.5);
	rx_freq[2] = (uint32_t)floor(600000 / 122.88e6 * (1 << 30) + 0.5);

	/* set default rx sample rate */
	*rx_rate = 1280;

	/* set default tx phase increment */
	*tx_freq = (uint32_t)floor(600000 / 122.88e6 * (1 << 30) + 0.5);

	/* set tx ramp */
	size = 1001;
	ramp[0] = 0.0;
	for (i = 1; i <= size; ++i)
	{
		ramp[i] = ramp[i - 1] + a[0] - a[1] * cos(2.0 * M_PI * i / size) + a[2] * cos(4.0 * M_PI * i / size) - a[3] * cos(6.0 * M_PI * i / size);
	}
	scale = 4.1e6 / ramp[size];
	for (i = 0; i <= size; ++i)
	{
		tx_ramp[i] = (int32_t)floor(ramp[i] * scale + 0.5);
	}
	*tx_size = size;

	/* set default tx level */
	*tx_level = 21910;

	/* set ps level */
	*ps_level = 18716;

	/* set default tx mux channel */
	*tx_rst &= ~16;

	/* reset tx and codec DAC fifo */
	*tx_rst &= ~3;
	*tx_rst |= 3;

	/* reset tx lo */
	*lo_rst &= ~4;
	*lo_rst |= 4;
	*rx_rst |= 4;
	
	calc_log_lookup();

	if ((sock_ep2 = socket(AF_INET, SOCK_DGRAM, 0)) < 0)
	{
		perror("socket");
		return EXIT_FAILURE;
	}

	memset(&hwaddr, 0, sizeof(hwaddr));
	strncpy(hwaddr.ifr_name, "eth0", IFNAMSIZ - 1);
	ioctl(sock_ep2, SIOCGIFHWADDR, &hwaddr);
	for (i = 0; i < 6; ++i) reply[i + 3] = hwaddr.ifr_addr.sa_data[i];

	setsockopt(sock_ep2, SOL_SOCKET, SO_REUSEADDR, (void *)&yes, sizeof(yes));

	tv.tv_sec = 0;
	tv.tv_usec = 1000;
	setsockopt(sock_ep2, SOL_SOCKET, SO_RCVTIMEO, (void *)&tv, sizeof(tv));

	memset(&addr_ep2, 0, sizeof(addr_ep2));
	addr_ep2.sin_family = AF_INET;
	addr_ep2.sin_addr.s_addr = htonl(INADDR_ANY);
	addr_ep2.sin_port = htons(1024);

	if (bind(sock_ep2, (struct sockaddr *)&addr_ep2, sizeof(addr_ep2)) < 0)
	{
		perror("bind");
		return EXIT_FAILURE;
	}

	pthread_attr_init(&attr);
	pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
	pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
	param.sched_priority = 99;
	pthread_attr_setschedparam(&attr, &param);
	if (pthread_create(&thread, &attr, handler_keyer, NULL) < 0)
	{
		perror("pthread_create");
		return EXIT_FAILURE;
	}
	pthread_detach(thread);

	while (1)
	{
		memset(iovec, 0, sizeof(iovec));
		memset(datagram, 0, sizeof(datagram));

		for (i = 0; i < 8; ++i)
		{
			memcpy(buffer[i], id, 4);
			iovec[i][0].iov_base = buffer[i];
			iovec[i][0].iov_len = 1032;
			datagram[i].msg_hdr.msg_iov = iovec[i];
			datagram[i].msg_hdr.msg_iovlen = 1;
			datagram[i].msg_hdr.msg_name = &addr_from[i];
			datagram[i].msg_hdr.msg_namelen = sizeof(addr_from[i]);
		}

		ts.tv_sec = 0;
		ts.tv_nsec = 1000000;

		size = recvmmsg(sock_ep2, datagram, 8, 0, &ts);
		if (size < 0 && errno != EAGAIN)
		{
			perror("recvfrom");
			return EXIT_FAILURE;
		}

		for (i = 0; i < size; ++i)
		{
			memcpy(&code, buffer[i], 4);
			switch (code)
			{
			case 0x0201feef:
				if (!tx_mux_data)
				{
					while (*tx_cntr > 3844) usleep(1000);
					if (*tx_cntr == 0) for (j = 0; j < 2520; ++j) *fifo = 0;
					if ((*gpio_out & 1) | (*gpio_in & 1))
					{
						for (j = 0; j < 504; j += 8)
						{
							*fifo = tx_eer_data ? *(uint32_t *)(buffer[i] + 16 + j) : 0;
							*fifo = *(uint32_t *)(buffer[i] + 20 + j);
						}
						for (j = 0; j < 504; j += 8)
						{
							*fifo = tx_eer_data ? *(uint32_t *)(buffer[i] + 528 + j) : 0;
							*fifo = *(uint32_t *)(buffer[i] + 532 + j);
						}
					}
					else
					{
						for (j = 0; j < 252; ++j) *fifo = 0;
					}
				}
				uint8_t *frame = buffer[i] + 11;
				
				if (frame[0] & 0x01)
				{
					tx_mox = 1; 
				}
				else
				{
					tx_mox = 0; 		
				}
				if (tx_mox && tx_mox_data == 0)
				{
					printf("command %x transmit freq: %d\n", frame[0], freq_data[0]); 
					tx_mox_data = 1;
					icom_write(freq_data[0], 1, 0);
				}
				if (!tx_mox && tx_mox_data == 1)
				{
					printf("command %x receive freq %d\n",frame[0], freq_data[0]);
					tx_mox_data = 0;
					icom_write(freq_data[0], 1, 0);
				}
				
				process_ep2(buffer[i] + 11);
				process_ep2(buffer[i] + 523);
				break;
			case 0x0002feef: // Discovery packet received
				printf("Received discover packet response %x %x %x %x %x %x %x %x %x %x %x\n", reply[0], reply[1], reply[2], reply[3], reply[4], reply[5], reply[6], reply[7], reply[8], reply[9], reply[10]);
				reply[2] = 2 + active_thread; // Status 0x02 is normal 0x03 busy
				memset(buffer[i], 0, 60);
				memcpy(buffer[i], reply, 11);
				sendto(sock_ep2, buffer[i], 60, 0, (struct sockaddr *)&addr_from[i], sizeof(addr_from[i]));
				break;
			case 0x0004feef: // Stop stream packet
				printf("Received Stop stream packet\n");
				enable_thread = 0;
				while (active_thread) usleep(1000);
				break;
			case 0x0104feef: // Start stream packet
				printf("Received Start stream packet\n");
			case 0x0204feef:
			case 0x0304feef:
				enable_thread = 0;
				while (active_thread) usleep(1000);
				memset(&addr_ep6, 0, sizeof(addr_ep6));
				addr_ep6.sin_family = AF_INET;
				addr_ep6.sin_addr.s_addr = addr_from[i].sin_addr.s_addr;
				addr_ep6.sin_port = addr_from[i].sin_port;
				enable_thread = 1;
				active_thread = 1;
				rx_sync_data = 0;
				/* reset rx los */
				*lo_rst &= ~3;
				*lo_rst |= 3;
				if (pthread_create(&thread, NULL, handler_ep6, NULL) < 0)
				{
					perror("pthread_create");
					return EXIT_FAILURE;
				}
				pthread_detach(thread);
				break;
			}
		}
	}
	close(sock_ep2);

	return EXIT_SUCCESS;
}

/*
| C0 Value | Command | C1 - C4 Format |
|  ---  ---  ---  -|-  ---  ---  --|  ---  ---  ---  ---  --|
| 0x00 | General / sample rate | C1 : 0x00 = 48k, 0x01 = 96k, 0x02 = 192k, 0x03 = 384k |
| 0x02 | TX VFO frequency | C1 - C4 : 32 - bit frequency(Hz, big - endian) |
| 0x04 | RX1(DDC0) frequency | C1 - C4 : 32 - bit frequency(Hz, big - endian) |
| 0x06 | RX2(DDC1) frequency | C1 - C4 : 32 - bit frequency(Hz, big - endian) |
| 0x08 | RX3(DDC2) frequency | C1 - C4 : 32 - bit frequency(Hz, big - endian) |
| 0x0A | RX4(DDC3) frequency | C1 - C4 : 32 - bit frequency(Hz, big - endian) |
| 0x0C | RX5(DDC4) frequency | C1 - C4 : 32 - bit frequency(Hz, big - endian) |
| 0x0E | RX6 frequency | C1 - C4 : 32 - bit frequency(Hz, big - endian) |
| 0x10 | RX7 frequency | C1 - C4 : 32 - bit frequency(Hz, big - endian) |
| 0x12 | TX drive, mic boost, filters | C1 - C4 : TX drive level, filter settings(device - specific) |
| 0x14 | Preamp, mic PTT / bias, RX step atten | C1 : preamp / attenuation settings |
| 0x16 | Step atten ADC1 / ADC2, CW keyer | C1 - C4 : attenuator values, CW keyer settings |
| 0x1C | ADC assignments, TX atten | C1 - C4 : ADC - to - DDC mapping, TX attenuation |
| 0x1E | CW enable, sidetone, RF delay | C1 - C4 : CW enable, sidetone level, RF delay |
| 0x20 | CW hang delay, sidetone freq | C1 - C4 : hang delay time, sidetone frequency |
| 0x22 | EER PWM min / max | C1 - C4 : envelope PWM parameters |
| 0x24 | BPF2, PureSignal enable | C1 - C4 : BPF2 settings, PureSignal control |
*/

void process_ep2(uint8_t *frame)
{
	uint32_t freq;
	uint16_t data;
	uint32_t data32;
	uint8_t ptt, preamp, att, boost;
	uint8_t data8;

	switch (frame[0])
	{
	case 0:
	case 1:
		receivers = ((frame[4] >> 3) & 7) + 1;
		data = (frame[4] >> 7) & 1;
		if (rx_sync_data != data)
		{
			rx_sync_data = data;
			if (rx_sync_data)
			{
				rx_freq[1] = rx_freq[0];
				/* reset rx los */
				*lo_rst &= ~3;
				*lo_rst |= 3;
			}
		}
		tx_eer_data = frame[2] & 1;

		/* set output pins */
		ptt = frame[0] & 0x01;
		att = frame[3] & 0x03;
		preamp = ptt | (*gpio_in & 1) ? 0 : (frame[3] & 0x04) >> 2 | (rx_att_data == 0);
		*gpio_out = (frame[2] & 0x1e) << 3 | att << 2 | preamp << 1 | ptt;

		/* set rx sample rate */
		rate = frame[1] & 3;
		switch (frame[1] & 3)
		{
		case 0:
			*rx_rate = 1280;
			break;
		case 1:
			*rx_rate = 640;
			break;
		case 2:
			*rx_rate = 320;
			break;
		case 3:
			*rx_rate = 160;
			break;
		}
		break;
	case 2:
	case 3:
		/* set tx phase increment */
		freq = ntohl(*(uint32_t *)(frame + 1));
		if (freq < freq_min || freq > freq_max) break;
		*tx_freq = (uint32_t)floor(freq / 122.88e6 * (1 << 30) + 0.5);
		if (freq_data[0] != freq)
		{
			freq_data[0] = freq;
			icom_write(freq_data[0], 0, 0);
			//printf("Command %d Freq: %d\n", frame[0], freq_data[0]);
		}
		break;
	case 4:
	case 5:
		/* set rx phase increment */
		freq = ntohl(*(uint32_t *)(frame + 1));
		if (freq < freq_min || freq > freq_max) break;
		rx_freq[0] = (uint32_t)floor(freq / 122.88e6 * (1 << 30) + 0.5);
		if (rx_sync_data) rx_freq[1] = rx_freq[0];
		if (freq_data[1] != freq)
		{
			freq_data[1] = freq;
			if (rx_sync_data)
			{
				/* reset rx los */
				*lo_rst &= ~3;
				*lo_rst |= 3;
			}
		}
		if (freq_data[0] != freq)
		{
			freq_data[0] = freq;
			icom_write(freq_data[0], 0, 0);
			//printf("Command %d Freq: %d\n", frame[0], freq_data[0]);
		}
		break;
#ifndef THETIS
	case 6:
	case 7:
		/* set rx phase increment */
		if (rx_sync_data) break;
		freq = ntohl(*(uint32_t *)(frame + 1));
		if (freq < freq_min || freq > freq_max) break;
		rx_freq[1] = (uint32_t)floor(freq / 122.88e6 * (1 << 30) + 0.5);
		if (freq_data[2] != freq)
		{
			freq_data[2] = freq;
		}
		break;
	case 8:
	case 9:
		/* set rx phase increment */
		freq = ntohl(*(uint32_t *)(frame + 1));
		if (freq < freq_min || freq > freq_max) break;
		rx_freq[2] = (uint32_t)floor(freq / 122.88e6 * (1 << 30) + 0.5);
		break;
#else
	case 6:
	case 7:
		/* set rx phase increment */
		if (rx_sync_data) break;
		freq = ntohl(*(uint32_t *)(frame + 1));
		if (freq < freq_min || freq > freq_max) break;
		rx_freq[1] = (uint32_t)floor(freq / 122.88e6 * (1 << 30) + 0.5);
		break;
	case 8:
	case 9:
		/* set rx phase increment */
		freq = ntohl(*(uint32_t *)(frame + 1));
		if (freq < freq_min || freq > freq_max) break;
		rx_freq[2] = (uint32_t)floor(freq / 122.88e6 * (1 << 30) + 0.5);
		if (freq_data[2] != freq)
		{
			freq_data[2] = freq;
			alex_update = 1;
			if (i2c_misc) misc_update = 1;
			if (i2c_nucleo) nucleo_update = 1;
			if (i2c_arduino)
			{
				data = freq / 1000;
				if (data != i2c_ard_frx2_data)
				{
					i2c_ard_frx2_data = data;
					ioctl(i2c_fd, I2C_SLAVE, ADDR_ARDUINO);
					i2c_write_addr_data16(i2c_fd, 0x02, data);
				}
			}
		}
		break;
#endif
	case 18:
	case 19:
		data = (frame[2] & 0x40) << 9 | frame[4] << 8 | frame[3];
		/* configure level */
		data = frame[1];
		*tx_level = (int16_t)floor(data * 85.920 + 0.5);
		break;
	case 20:
	case 21:
		rx_att_data = frame[2];
		rx_preamp_data = frame[1];
		rxtx_antenna = frame[4];
		rx_split_antenna = frame[3];
		icom_write(freq_data[0], 0, 1);
		printf("Command 0x14 data C1 %x C2 %x C3 %x C4 %x\n", frame[1], frame[2], frame[3], frame[4]);
		break;
	case 22:
	case 23:
		cw_reversed = (frame[2] >> 6) & 1;
		cw_speed = frame[3] & 63;
		cw_mode = (frame[3] >> 6) & 3;
		cw_weight = frame[4] & 127;
		cw_spacing = (frame[4] >> 7) & 1;
		break;
	case 28:
	case 29:
		break;
	case 30:
	case 31:
		cw_int_data = frame[1] & 1;
		dac_level_data = frame[2];
		cw_delay = frame[3];
		break;
	case 32:
	case 33:
		cw_hang = (frame[1] << 2) | (frame[2] & 3);
		break;
	}
}

void *handler_ep6(void *arg)
{
	int i, j, k, m, n, size, rate_counter;
	int data_offset, header_offset;
	uint32_t counter;
	uint16_t value;
	uint32_t audio[512];
	uint8_t data[4 * 4096];
	uint8_t buffer[25 * 1032];
	uint8_t *pointer;
	struct iovec iovec[25][1];
	struct mmsghdr datagram[25];
	uint8_t id[4] = { 0xef, 0xfe, 1, 6 };
	uint8_t header[40] =
	{
		127,
		127,
		127,
		0,
		0,
		33,
		17,
		21,
		127,
		127,
		127,
		8,
		0,
		0,
		0,
		0,
		127,
		127,
		127,
		16,
		0,
		0,
		0,
		0,
		127,
		127,
		127,
		24,
		0,
		0,
		0,
		0,
		127,
		127,
		127,
		32,
		66,
		66,
		66,
		66
	};

	memset(audio, 0, sizeof(audio));
	memset(iovec, 0, sizeof(iovec));
	memset(datagram, 0, sizeof(datagram));

	for (i = 0; i < 25; ++i)
	{
		memcpy(buffer + i * 1032, id, 4);
		iovec[i][0].iov_base = buffer + i * 1032;
		iovec[i][0].iov_len = 1032;
		datagram[i].msg_hdr.msg_iov = iovec[i];
		datagram[i].msg_hdr.msg_iovlen = 1;
		datagram[i].msg_hdr.msg_name = &addr_ep6;
		datagram[i].msg_hdr.msg_namelen = sizeof(addr_ep6);
	}

	header_offset = 0;
	counter = 0;
	rate_counter = 1 << rate;
	k = 0;

	/* reset rx fifo */
	*rx_rst &= ~1;
	*rx_rst |= 1;

	while (1)
	{
		if (!enable_thread) break;
		size = receivers * 6 + 2;
		n = 504 / size;
		m = 256 / n;

		while (*rx_cntr < m * n * 16) usleep(1000);
		memcpy_from_fifo(data, fifo, m * n * 64);
		
		data_offset = 0;
		for (i = 0; i < m; ++i)
		{
			*(uint32_t *)(buffer + i * 1032 + 4) = htonl(counter);
			++counter;
		}

		for (i = 0; i < m * 2; ++i)
		{
			pointer = buffer + i * 516 - i % 2 * 4 + 8;
			memcpy(pointer, header + header_offset, 8);
			pointer[3] |= (*gpio_in & 7) | cw_ptt;
			if (header_offset == 8)
			{
				value = xadc[24] >> 3;
				pointer[6] = (value >> 8) & 0xff;
				pointer[7] = value & 0xff;
			}
			else if (header_offset == 16)
			{
				value = xadc[16] >> 3;
				pointer[4] = (value >> 8) & 0xff;
				pointer[5] = value & 0xff;
				value = xadc[17] >> 3;
				pointer[6] = (value >> 8) & 0xff;
				pointer[7] = value & 0xff;
			}
			else if (header_offset == 24)
			{
				value = xadc[25] >> 3;
				pointer[4] = (value >> 8) & 0xff;
				pointer[5] = value & 0xff;
			}
			header_offset = header_offset >= 32 ? 0 : header_offset + 8;

			pointer += 8;
			memset(pointer, 0, 504);
			for (j = 0; j < n; ++j)
			{
				memcpy(pointer, data + data_offset, size > 14 ? 12 : size - 2);
				if (size > 14)
				{
#ifndef THETIS
					memcpy(pointer + 12, data + 18 + data_offset, size > 26 ? 12 : size - 14);
#else
					memcpy(pointer + 12, data + 12 + data_offset, size > 32 ? 18 : size - 14);
#endif
				}
				data_offset += 32;
				pointer += size;
			}
		}
		sendmmsg(sock_ep2, datagram, m, 0);
	}

	active_thread = 0;

	return NULL;
}

static inline int cw_input()
{
	int input;
	if (!cw_int_data) return 0;
	input = (*gpio_in >> 1) & 3;
	if (cw_reversed) input = (input & 1) << 1 | input >> 1;
	return input;
}

static inline void cw_on()
{
	int delay = 1200 / cw_speed;
	if (cw_delay < delay) delay = cw_delay;
	/* PTT on */
	*tx_rst |= 32;
	cw_ptt = 1;
	*tx_rst |= 16;
	tx_mux_data = 1;
	while (delay--)
	{
		usleep(1000);
		cw_memory[0] = cw_input();
		if (cw_mode == 1 && !cw_memory[0]) cw_memory[1] = 0;
		else cw_memory[1] |= cw_memory[0];
	}
	*tx_rst |= 4; /* RF on */
}

static inline void cw_off()
{
	int delay = 1200 / cw_speed;
	if (cw_delay < delay) delay = cw_delay;
	while (delay--)
	{
		usleep(1000);
		cw_memory[0] = cw_input();
		cw_memory[1] |= cw_memory[0];
	}
	*tx_rst &= ~4; /* RF off */
	cw_ptt_delay = cw_hang > 0 ? cw_hang : 10;
}

static inline void cw_ptt_off()
{
	if (--cw_ptt_delay > 0) return;
	/* PTT off */
	*tx_rst &= ~32;
	cw_ptt = 0;
	/* reset tx fifo */
	*tx_rst &= ~1;
	*tx_rst |= 1;
	*tx_rst &= ~16;
	tx_mux_data = 0;
}

static inline void cw_signal_delay(int code)
{
	int delay = code ? 1200 / cw_speed : 3600 * cw_weight / (50 * cw_speed);
	delay -= cw_delay;
	if (delay < 0) delay = 0;
	while (delay--)
	{
		usleep(1000);
		cw_memory[0] = cw_input();
		if (cw_mode == 1 && !cw_memory[0]) cw_memory[1] = 0;
		else cw_memory[1] |= cw_memory[0];
	}
}

static inline void cw_space_delay(int code)
{
	int delay = code ? 1200 / cw_speed - cw_delay : 2400 / cw_speed;
	if (delay < 0) delay = 0;
	while (delay--)
	{
		usleep(1000);
		if (cw_ptt) cw_ptt_off();
		cw_memory[0] = cw_input();
		cw_memory[1] |= cw_memory[0];
	}
}

void *handler_keyer(void *arg)
{
	int state, delay;

	while (1)
	{
		usleep(1000);
		if (cw_ptt) cw_ptt_off();
		if (!(cw_memory[0] = cw_input())) continue;

		if (cw_mode == 0)
		{
			if (cw_memory[0] & 1)
			{
				cw_on();
				while (cw_memory[0] & 1)
				{
					usleep(1000);
					cw_memory[0] = cw_input();
				}
				cw_off();
			}
			else
			{
				cw_on();
				delay = 1200 / cw_speed - cw_delay;
				if (delay > 0) usleep(delay * 1000);
				cw_off();
				cw_space_delay(1);
			}
		}
		else
		{
			state = 1;
			cw_memory[1] = cw_memory[0];
			while (1)
			{
				if (cw_memory[1] & (1 << state))
				{
					cw_memory[1] = 0;
					cw_on();
					cw_signal_delay(state);
					cw_off();
					cw_space_delay(1);
					cw_memory[1] &= ~(1 << state);
					cw_memory[1] |= cw_memory[0];
				}
				if (cw_memory[1])
				{
					state ^= 1;
				}
				else
				{
					if (cw_spacing)
					{
						state = 1;
						cw_space_delay(0);
						if (cw_memory[1]) continue;
					}
					break;
				}
			}
		}
	}

	return NULL;
}
