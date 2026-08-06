/* GPIO Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"



#include <sys/param.h>
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "protocol_examples_common.h"

#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/sys.h"
#include <lwip/netdb.h>


#include "esp_timer.h"

#include "rom/ets_sys.h"
#include "rom/gpio.h"


#include "freertos/semphr.h"



#define PORT                        4444 
#define KEEPALIVE_IDLE              5
#define KEEPALIVE_INTERVAL          5
#define KEEPALIVE_COUNT             3

#define BITS_SLOW_TRANSFER	    4 	// enough for one hex character and plenty for each communication party to know the other hasn't gone AWOL

#define SLOW_TICK_MAX_DELAY	8000	// the maximum number of esp cycles in between request pulses before slow pre-reading should be aborted and retried

#define FIRST_KEY_DELAY_US	1	// the delay in us between the calculator sending a rising edge on the tip to writing the first bit pair during fast writes 

#define FRAME_BUFFER_SIZE	52
#define NUM_FRAME_BUFFERS	5

#define FAST_LCD_MAX_DELAY	8000

bool firstSampleTCP = true;
uint64_t timeLastPulseUs, timeBeginUsTCP, numSamplesTCP;
//avg * oldSum/newSum + nextSample/newSum
double maxTCP = 0.0f, minTCP = 90001.0f, meanTCP, lastReportPulse, calcClock = 6.0;
uint32_t ccountStart, ccountEnd, bitPairDelayReadUS = 7, bitPairDelayWriteUS = 2;

bool keyMemoryTouched = true;
bool byteReceived = false;
uint8_t currentRegion = 0;
int currentScreenByteSend = 0;

enum currentStateEnum {STATE_SLOW_PREREAD, STATE_FAST_READ, STATE_SLOW_PREWRITE, STATE_FAST_WRITE};
uint8_t currentState = STATE_SLOW_PREREAD;
// this keeps track of the curent state of the state machine that the controller iterates through over the course of a given frame, this works better than the original solution of 
// reading the state of the ring immediately after an ISR (triggered by the rising edge of the signal on the tip) to infer what the calculator wants to do for a few reasons:
//
// - synchronization between both parties is explicitly ensured before each fast transfer so that, in the event of a desync, they resync faster and more cleanly without the microcontroller
//  having to wait for a ring state transition. The configuration of the GPIOs is also formalized 
//
// - it grants us a built-in method of inferring the calc's clock speed (using the time in between clocks during preread requests)
//
// - it means the calculator doesn't have to wait around after initiating each fast transfer to give the microcontroller time to read the ring
//
// STATE_SLOW_PREREAD
// is slow-reading from the calc the byte indicating it wants to fast send the keypad data, if too much time has passed since the last clock pulse, assume that 
// the calculator has gone AWOL and start the transfer all over again. During this state we can measure the time in between pulses and infer the calculator's clock speed 
// relative to that of the controller, using it to adjust the delays between bit pairs during fast-transfers
// (the calc's clock is temperature/voltage/manufacture dependent because it runs on an RC tank circuit, more info on cemetech.net/forum/viewtopic.php?t=8936&start=0).
// This is followed by the controller reflecting the value it recieved from the calc, confirming that it is present and ready to perform a fast read, the calc should wait 
// for a handful of Useconds to let the controller set up its GPIOs correctly (we are going to be routinely switching between reading and writing)
//
// STATE_FAST_READ
// read keypad data
//
// STATE_SLOW_PREWRITE
// slow-read again before writing a video frame
//
// STATE_FAST_WRITE
// write the next frame's worth of video data


union dataField32Union
{
	struct
	{	
		bool b0 : 1;
		bool b1 : 1;
		bool b2 : 1;
		bool b3 : 1;
		bool b4 : 1;
		bool b5 : 1;
		bool b6 : 1;
		bool b7 : 1;
		bool b8 : 1;
		bool b9 : 1;
		bool b10 : 1;
		bool b11 : 1;
		bool b12 : 1;
		bool b13 : 1;
		bool b14 : 1;
		bool b15 : 1;
		bool b16 : 1;
		bool b17 : 1;
		bool b18 : 1;
		bool b19 : 1;
		bool b20 : 1;
		bool b21 : 1;
		bool b22 : 1;
		bool b23 : 1;
		bool b24 : 1;
		bool b25 : 1;
		bool b26 : 1;
		bool b27 : 1;
		bool b28 : 1;
		bool b29 : 1;
		bool b30 : 1;
		bool b31 : 1;
	} bitField;

	uint32_t readVal;
};

union dataField32Union hn0_local, hn1_local, hn2_local, hn3_local, hn4_local, hn5_local, hn6_local, hn7_local;

union dataField32Union keyDataRegions[2][4];

//union dataField32Union hn0_shared, hn1_shared, hn2_shared, hn3_shared, hn4_shared, hn5_shared, hn6_shared, hn7_shared;
// this will give the gpio thread ownership over the buffers used to store keypad data so that the wifi thread will be forced to block if it wants to to touch them
// while they are being written to by the gpio thread
//SemaphoreHandle_t keypadDataMutex = NULL;


union dataField8Union
{
	struct
	{	
		bool b0 : 1;
		bool b1 : 1;
		bool b2 : 1;
		bool b3 : 1;
		bool b4 : 1;
		bool b5 : 1;
		bool b6 : 1;
		bool b7 : 1;
	} bitField;

	uint8_t readVal;
};

struct dataOutTCP
{
	union dataField8Union buttonData[2]; // two keypad regions worth of bits
	double timingData[5];
};

struct dataInTCP
{
	union dataField8Union frameBuffer[FRAME_BUFFER_SIZE]; 
};

//TODO implement a circular buffer full of frames to send to the calculator so that, at the expense of some extra input delay, the tcp thread can keep the linkport thread fed despite its communication events
//happening less frequently
uint8_t currentSendFrameBuffer;
union dataField8Union frameBuffer_circular_buffer[NUM_FRAME_BUFFERS][FRAME_BUFFER_SIZE];
union dataField32Union marioGfx[FRAME_BUFFER_SIZE][4];

// TODO have the main thread periodically check this number and if it doesn't change in value (overflow doesn't matter, just equivalency) for a given number of microseconds in response to the GPIO ISR getting
// activated, switch to the first state and change GPIO interrupt modes accordingly
int heartbeatCounter = 0, lastHeartBeatCounter = 0;

struct dataOutTCP packOutTCP;
struct dataInTCP packInTCP;

static const char *TAG = "example";

static void tcp_server_task(void *pvParameters)
{
    char addr_str[128];
    int addr_family = (int)pvParameters;
    int ip_protocol = 0;
    int keepAlive = 1;
    int keepIdle = KEEPALIVE_IDLE;
    int keepInterval = KEEPALIVE_INTERVAL;
    int keepCount = KEEPALIVE_COUNT;
    struct sockaddr_storage dest_addr;


    if (addr_family == AF_INET) {
        struct sockaddr_in *dest_addr_ip4 = (struct sockaddr_in *)&dest_addr;
        dest_addr_ip4->sin_addr.s_addr = htonl(INADDR_ANY);
        dest_addr_ip4->sin_family = AF_INET;
        dest_addr_ip4->sin_port = htons(PORT);
        ip_protocol = IPPROTO_IP;
    }


    int listen_sock = socket(addr_family, SOCK_STREAM, ip_protocol);
    if (listen_sock < 0) {
        ESP_LOGE(TAG, "Unable to create socket: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }
    int opt = 1;
    setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    ESP_LOGI(TAG, "Socket created");

    int err = bind(listen_sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
    if (err != 0) {
        ESP_LOGE(TAG, "Socket unable to bind: errno %d", errno);
        ESP_LOGE(TAG, "IPPROTO: %d", addr_family);
        goto CLEAN_UP;
    }
    ESP_LOGI(TAG, "Socket bound, port %d", PORT);

    err = listen(listen_sock, 1);
    if (err != 0) {
        ESP_LOGE(TAG, "Error occurred during listen: errno %d", errno);
        goto CLEAN_UP;
    }

    while (1) {

        ESP_LOGI(TAG, "Socket listening");

        struct sockaddr_storage source_addr; // Large enough for both IPv4 or IPv6
        socklen_t addr_len = sizeof(source_addr);
        int sock = accept(listen_sock, (struct sockaddr *)&source_addr, &addr_len);
        if (sock < 0) {
            ESP_LOGE(TAG, "Unable to accept connection: errno %d", errno);
            break;
        }

        // Set tcp keepalive option
        setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &keepAlive, sizeof(int));
        setsockopt(sock, IPPROTO_TCP, TCP_KEEPIDLE, &keepIdle, sizeof(int));
        setsockopt(sock, IPPROTO_TCP, TCP_KEEPINTVL, &keepInterval, sizeof(int));
        setsockopt(sock, IPPROTO_TCP, TCP_KEEPCNT, &keepCount, sizeof(int));
        // Convert ip address to string

        if (source_addr.ss_family == PF_INET) {
            inet_ntoa_r(((struct sockaddr_in *)&source_addr)->sin_addr, addr_str, sizeof(addr_str) - 1);
        }

        ESP_LOGI(TAG, "Socket accepted ip address: %s", addr_str);

	while (1)
	{
		// this could be replaced with a queue of keydata to send in sequence in the event of a network availaiblity interruption

		// critical region, touching memory shared with gpio thread
		//if (xSemaphoreTake(keypadDataMutex, portMAX_DELAY) && (keyMemoryTouched == false))
		//{


		if (keyMemoryTouched == false)
		{
			packOutTCP.buttonData[0].bitField.b0 = hn0_local.bitField.b5;
			packOutTCP.buttonData[0].bitField.b1 = hn0_local.bitField.b17;
			packOutTCP.buttonData[0].bitField.b2 = hn1_local.bitField.b5;
			packOutTCP.buttonData[0].bitField.b3 = hn1_local.bitField.b17;
			packOutTCP.buttonData[0].bitField.b4 = hn2_local.bitField.b5;
			packOutTCP.buttonData[0].bitField.b5 = hn2_local.bitField.b17;
			packOutTCP.buttonData[0].bitField.b6 = hn3_local.bitField.b5;
			packOutTCP.buttonData[0].bitField.b7 = hn3_local.bitField.b17;

			packOutTCP.buttonData[1].bitField.b0 = hn4_local.bitField.b5;
			packOutTCP.buttonData[1].bitField.b1 = hn4_local.bitField.b17;
			packOutTCP.buttonData[1].bitField.b2 = hn5_local.bitField.b5;
			packOutTCP.buttonData[1].bitField.b3 = hn5_local.bitField.b17;
			packOutTCP.buttonData[1].bitField.b4 = hn6_local.bitField.b5;
			packOutTCP.buttonData[1].bitField.b5 = hn6_local.bitField.b17;
			packOutTCP.buttonData[1].bitField.b6 = hn7_local.bitField.b5;
			packOutTCP.buttonData[1].bitField.b7 = hn7_local.bitField.b17;

		}


		//	xSemaphoreGive(keypadDataMutex);
		//}

		timeBeginUsTCP = esp_timer_get_time();

		send(sock, (void*)(&packOutTCP), sizeof(struct dataOutTCP), 0); 
		int lengthRecvFramebuff = recv(sock, (void*)(&packInTCP), sizeof(struct dataInTCP), 0);

		// check that we got the right number of bytes before copying 
		/*
		if (lengthRecvFramebuff == sizeof(dataInTCP))
		{
			

		}
		*/


		uint64_t durationTCP = esp_timer_get_time() - timeBeginUsTCP;

		if (firstSampleTCP) 
		{
			meanTCP = durationTCP;
			numSamplesTCP = 1;
			firstSampleTCP = false;
		}
		else
		{
			meanTCP	= ((meanTCP * (double)(numSamplesTCP)) + (double)(durationTCP)) / (numSamplesTCP + 1);
			numSamplesTCP++;
		}

		if (durationTCP < minTCP) minTCP = durationTCP;
		if (durationTCP > maxTCP) maxTCP = durationTCP;

		packOutTCP.timingData[0] = minTCP;
		packOutTCP.timingData[1] = maxTCP;
		packOutTCP.timingData[2] = meanTCP;
		packOutTCP.timingData[3] = lastReportPulse;
		packOutTCP.timingData[4] = calcClock;		

		// block to give control to RTOS
		vTaskDelay(10 / portTICK_PERIOD_MS);
	}

        shutdown(sock, 0);
        close(sock);
    }

CLEAN_UP:
    close(listen_sock);
    vTaskDelete(NULL);
}




/**
 * Brief:
 * This test code shows how to configure gpio and how to use gpio interrupt.
 *
 * GPIO status:
 * GPIO18: output (ESP32C2/ESP32H2 uses GPIO8 as the second output pin)
 * GPIO19: output (ESP32C2/ESP32H2 uses GPIO9 as the second output pin)
 * GPIO4:  input, pulled up, interrupt from rising edge and falling edge
 * GPIO5:  input, pulled up, interrupt from rising edge.
 *
 * Note. These are the default GPIO pins to be used in the example. You can
 * change IO pins in menuconfig.
 *
 * Test:
 * Connect GPIO18(8) with GPIO4
 * Connect GPIO19(9) with GPIO5
 * Generate pulses on GPIO18(8)/19(9), that triggers interrupt on GPIO4/5
 *
 */

#define GPIO_OUTPUT_TIP_IO    CONFIG_GPIO_OUTPUT_1
#define GPIO_OUTPUT_TIP_SEL  1ULL<<GPIO_OUTPUT_TIP_IO
#define GPIO_OUTPUT_RING_IO    CONFIG_GPIO_OUTPUT_0
#define GPIO_OUTPUT_RING_SEL  1ULL<<GPIO_OUTPUT_RING_IO

/*
 * Let's say, GPIO_OUTPUT_IO_0=18, GPIO_OUTPUT_IO_1=19
 * In binary representation,
 * 1ULL<<GPIO_OUTPUT_IO_0 is equal to 0000000000000000000001000000000000000000 and
 * 1ULL<<GPIO_OUTPUT_IO_1 is equal to 0000000000000000000010000000000000000000
 * GPIO_OUTPUT_PIN_SEL                0000000000000000000011000000000000000000
 * */

// btw input 1 actually corresponds to pin 5 and input 0 to pin 17, I'm just lazy so I haven't edited Kconfig.projbuild in this directory to reflect that
// and have made the executive decision to defer this task to my future self, I believe in u, u can do dis!
#define GPIO_TIP_IO     CONFIG_GPIO_INPUT_1
#define GPIO_TIP_SEL  1ULL<<GPIO_TIP_IO
#define GPIO_RING_IO     CONFIG_GPIO_INPUT_0
#define GPIO_RING_SEL  1ULL<<GPIO_RING_IO
/*
 * Let's say, GPIO_TIP_IO=4, GPIO_RING_IO=5
 * In binary representation,
 * 1ULL<<GPIO_TIP_IO is equal to 0000000000000000000000000000000000010000 and
 * 1ULL<<GPIO_RING_IO is equal to 0000000000000000000000000000000000100000
 * GPIO_RING_SEL                0000000000000000000000000000000000110000
 * */
#define ESP_INTR_FLAG_DEFAULT 0

static QueueHandle_t gpio_evt_queue = NULL;

// inline assembly for getting the state of ccount without the overhead of a function call
static inline int32_t ASM_getCcount(void)
{
	int32_t r;
	asm volatile("rsr %0, ccount" : "=r"(r));
	return r;
}

// wait function that constantly polls ccount until the desired number of clock cycles have elapsed
static inline void busyWait(int32_t waitCycles)
{
	int32_t elapsed = 0, cycleStart = ASM_getCcount(), cycleNow;

	while (elapsed < waitCycles)
	{
		cycleNow = ASM_getCcount();
		if (cycleNow < cycleStart)
			elapsed = (0xFFFFFFFF - cycleStart) + cycleNow;
		else
			elapsed = cycleNow - cycleStart;
	}
}

uint8_t reflectPrint = 0;
int32_t ccountLastPulseTime, ccountCurrentPulseTime, espCyclesCalcBitBang, bitPairDelayReadEspCycles, bitPairDelayWriteEspCycles;
int32_t ccountLastLCDTime, ccountCurrentLCDTime, espCyclesLCDBitBang;
bool firstTime = true;

uint8_t slowReflectValue = 0, slowReadBits = 0;

int ringFailCount = 0, tipFailCount = 0;

//uint32_t lastTransitionState3;

void func_handshake(uint8_t nextState, uint8_t curStateID)
{

	if (firstTime)
	{
		firstTime = false;
		ccountLastPulseTime = ASM_getCcount();
	}

	ccountCurrentPulseTime = ASM_getCcount();
	if (ccountCurrentPulseTime < ccountLastPulseTime)
		espCyclesCalcBitBang = (0xFFFFFFFF - ccountLastPulseTime) + ccountCurrentPulseTime;
	else
		espCyclesCalcBitBang = ccountCurrentPulseTime - ccountLastPulseTime;
	ccountLastPulseTime = ccountCurrentPulseTime;

	
	// abort and retry preread, it's been too long between falling edges
	if (espCyclesCalcBitBang > SLOW_TICK_MAX_DELAY)
	{
		slowReflectValue = 0;
		slowReadBits = 0;
		currentState = STATE_SLOW_PREREAD;
		firstTime = true;
	}
	

	ets_delay_us(2);

	if (gpio_get_level(GPIO_RING_IO) == 0)
	{
		slowReflectValue |= 1 << slowReadBits++;

		// acknowledge that a zero was received
		if (slowReflectValue != (curStateID & ((1 << slowReadBits) - 1)))
		{
			ets_delay_us(30);
			slowReadBits = 0;
			slowReflectValue = 0;
			firstTime = true;
			currentState = STATE_SLOW_PREREAD;
			ringFailCount++;
		}
		else
		{
			// acknowledge that a one was received
			gpio_set_level(GPIO_TIP_IO, 0);		
			ets_delay_us(8);
		}
	}
	else if (gpio_get_level(GPIO_TIP_IO) == 0)
	{
		slowReflectValue |= 0 << slowReadBits++;

		if (slowReflectValue != (curStateID & ((1 << slowReadBits) - 1)))
		{
			ets_delay_us(30);
			slowReadBits = 0;
			slowReflectValue = 0;
			firstTime = true;
			currentState = STATE_SLOW_PREREAD;
			tipFailCount++;
		}
		else
		{
			// acknowledge that a one was received
			gpio_set_level(GPIO_RING_IO, 0);		
			ets_delay_us(8);
		}
	}		

	gpio_set_level(GPIO_RING_IO, 1);
	gpio_set_level(GPIO_TIP_IO, 1);

	gpio_set_intr_type(GPIO_TIP_IO, GPIO_INTR_NEGEDGE);
	gpio_set_intr_type(GPIO_RING_IO, GPIO_INTR_NEGEDGE);

	// all bits of handshake were collected
	if (slowReadBits == BITS_SLOW_TRANSFER)	
	{				
		firstTime = true;
		slowReflectValue = 0;
		slowReadBits = 0;

		// an approximate representation of the number of esp cycles to busy wait in between bit pairs during fast data exchange
		// should work out to around 1346
		bitPairDelayReadEspCycles = (espCyclesCalcBitBang * 45) / 214;
		currentState = nextState;
		// reset region counter in anticipation of fast keypad data transfer
		currentRegion = 0;
		currentScreenByteSend = 0;
		bitPairDelayWriteEspCycles = 800;
		// at this point we should change each pin's interrupt type in anticipation of the fast transfer sync pulses
		gpio_set_intr_type(GPIO_TIP_IO, GPIO_INTR_POSEDGE);
		gpio_set_intr_type(GPIO_RING_IO, GPIO_INTR_DISABLE);	
	}
}


static void IRAM_ATTR gpio_isr_handler(void* arg)
{	
//	gpio_set_intr_type(GPIO_RING_IO, GPIO_INTR_DISABLE);

	gpio_intr_disable(GPIO_TIP_IO);
	gpio_intr_disable(GPIO_RING_IO);
	taskDISABLE_INTERRUPTS();

	switch (currentState)
	{
		case STATE_SLOW_PREREAD:

			func_handshake(STATE_FAST_READ, 0b1010);

			break;


		case STATE_FAST_READ:
			if (currentRegion == 0)
			{
				ets_delay_us(FIRST_KEY_DELAY_US);
				keyMemoryTouched = true;
				hn0_local.readVal = REG_READ(GPIO_IN_REG);
				//busyWait(bitPairDelayReadEspCycles);
				ets_delay_us(bitPairDelayReadUS);
				hn1_local.readVal = REG_READ(GPIO_IN_REG);
				//busyWait(bitPairDelayReadEspCycles);
				ets_delay_us(bitPairDelayReadUS);
				hn2_local.readVal = REG_READ(GPIO_IN_REG);
				//busyWait(bitPairDelayReadEspCycles);
				ets_delay_us(bitPairDelayReadUS);
				hn3_local.readVal = REG_READ(GPIO_IN_REG);

				currentRegion = 1;	
			}
			else if (currentRegion == 1)
			{
				ets_delay_us(FIRST_KEY_DELAY_US);
				hn4_local.readVal = REG_READ(GPIO_IN_REG);
				//busyWait(bitPairDelayReadEspCycles);
				ets_delay_us(bitPairDelayReadUS);
				hn5_local.readVal = REG_READ(GPIO_IN_REG);
				//busyWait(bitPairDelayReadEspCycles);
				ets_delay_us(bitPairDelayReadUS);
				hn6_local.readVal = REG_READ(GPIO_IN_REG);
				//busyWait(bitPairDelayReadEspCycles);
				ets_delay_us(bitPairDelayReadUS);
				hn7_local.readVal = REG_READ(GPIO_IN_REG);

				// correctly configure GPIO interrupts in anticipation of the next handshake
				gpio_set_intr_type(GPIO_TIP_IO, GPIO_INTR_NEGEDGE);
				gpio_set_intr_type(GPIO_RING_IO, GPIO_INTR_NEGEDGE);

				byteReceived = true;
				keyMemoryTouched = false;	
				firstTime = true;
				slowReflectValue = 0;
				slowReadBits = 0;
				currentState = STATE_SLOW_PREWRITE;
				//currentState = STATE_SLOW_PREREAD;
			}
				
			break;


		case STATE_SLOW_PREWRITE:

			func_handshake(STATE_FAST_WRITE, 0b0110);

			break;


		case STATE_FAST_WRITE:
/*
			if (firstTime)
			{
				firstTime = false;
				ccountLastLCDTime = ASM_getCcount();
			}

			// if we are unplugged and plugged back in while a fast write is taking place then the first rising edge after a calculator-side handshake timeout 
			// will set off this timeout and return us to the first handshake state		
			ccountCurrentLCDTime = ASM_getCcount();
			if (ccountCurrentLCDTime < ccountLastLCDTime)
				espCyclesLCDBitBang = (0xFFFFFFFF - ccountLastLCDTime) + ccountCurrentLCDTime;
			else
				espCyclesLCDBitBang = ccountCurrentLCDTime - ccountLastLCDTime;
			ccountLastLCDTime = ccountCurrentLCDTime;		

			// if it's been too long since the last rising edge, assume that this one is actually here to set up a handshaking falling edge
			if (espCyclesLCDBitBang > FAST_LCD_MAX_DELAY)
			{
				slowReflectValue = 0;
				slowReadBits = 0;
				firstTime = true;
				currentState = STATE_SLOW_PREREAD;

				gpio_set_level(GPIO_RING_IO, 1);
				gpio_set_level(GPIO_TIP_IO, 1);

				gpio_set_intr_type(GPIO_TIP_IO, GPIO_INTR_NEGEDGE);
				gpio_set_intr_type(GPIO_RING_IO, GPIO_INTR_NEGEDGE);

				break;
			}

*/

			// during normal sync pulses the calculator will pull both lines high while during the stop pulse, and until it sends the next handshake falling edge, the calc will
			// send an end pulse by pulling the tip high but not the ring (it should be able to do this because the lines SHOULD both be high microcontroller side)
//			if (gpio_get_level(GPIO_RING_IO) == 1)
//			{
			// the first bits sent correspond to the least significant bits of the byte sent to the LCD

			//gpio_set_level(GPIO_TIP_IO,0);//packInTCP.frameBuffer[currentScreenByteSend].bitField.b0);
			//gpio_set_level(GPIO_RING_IO,0);//packInTCP.frameBuffer[currentScreenByteSend].bitField.b1);
			REG_WRITE(GPIO_OUT_REG, marioGfx[currentScreenByteSend][0].readVal);

			busyWait(bitPairDelayWriteEspCycles);
			//ets_delay_us(bitPairDelayWriteUS);

			//gpio_set_level(GPIO_TIP_IO,1);
			//gpio_set_level(GPIO_RING_IO,0);
			REG_WRITE(GPIO_OUT_REG, marioGfx[currentScreenByteSend][1].readVal);

			busyWait(bitPairDelayWriteEspCycles);
			//ets_delay_us(bitPairDelayWriteUS);

			//gpio_set_level(GPIO_TIP_IO,0);
			//gpio_set_level(GPIO_RING_IO,1);
			REG_WRITE(GPIO_OUT_REG, marioGfx[currentScreenByteSend][2].readVal);

			busyWait(bitPairDelayWriteEspCycles);
			//ets_delay_us(bitPairDelayWriteUS);

			//gpio_set_level(GPIO_TIP_IO,1);
			//gpio_set_level(GPIO_RING_IO,1);
			REG_WRITE(GPIO_OUT_REG, marioGfx[currentScreenByteSend][3].readVal);

			busyWait(bitPairDelayWriteEspCycles);

			currentScreenByteSend++;// = (currentScreenByteSend + 1) % FRAME_BUFFER_SIZE;	
			//currentScreenByteSend = FRAME_BUFFER_SIZE;

			// the graphic data we send is arbitrary so the last value we place on the tip may be a zero, preventing the calculator from pulling it high again to trigger the next byte transfer

			// if we don't pull it high again
			gpio_set_level(GPIO_RING_IO, 1);
			gpio_set_level(GPIO_TIP_IO, 1);
	
			if (currentScreenByteSend >= FRAME_BUFFER_SIZE)
			{
				//ets_delay_us(90);

				// correctly configure GPIO interrupts in anticipation of the next handshake
				gpio_set_intr_type(GPIO_TIP_IO, GPIO_INTR_NEGEDGE);
				gpio_set_intr_type(GPIO_RING_IO, GPIO_INTR_NEGEDGE);
				
				firstTime = true;
				slowReflectValue = 0;
				slowReadBits = 0;
//				
//				gpio_set_level(GPIO_RING_IO, 1);
//				gpio_set_level(GPIO_TIP_IO, 1);

				currentState = STATE_SLOW_PREREAD;
			}

			break;

		default:
			break;
	}	

	taskENABLE_INTERRUPTS();
	gpio_intr_enable(GPIO_TIP_IO);	
	gpio_intr_enable(GPIO_RING_IO);
//	gpio_set_intr_type(GPIO_RING_IO, GPIO_INTR_POSEDGE);
}

struct gpioIsrParams
{
    gpio_num_t gpio_num; 
    gpio_isr_t isr_handler; 
    void* args;
};

struct gpioIsrParams gpioParams[2];

// this is done in its own function to ensure that GPIO ISRs are serviced on core 0
void init_gpio_isr(void *pvParameters)
{
    //install gpio isr service
    gpio_install_isr_service(ESP_INTR_FLAG_DEFAULT);

    gpio_num_t gpio_num; gpio_isr_t isr_handler; void* args;

    struct gpioIsrParams *params = (struct gpioIsrParams*)pvParameters;

    gpio_num = (params[0]).gpio_num;
    isr_handler = (params[0]).isr_handler;
    args = (params[0]).args;

    //hook isr handler for specific gpio pin
    gpio_isr_handler_add(gpio_num, isr_handler, args);
 

    gpio_num = (params[1]).gpio_num;
    isr_handler = (params[1]).isr_handler;
    args = (params[1]).args;

    //hook isr handler for specific gpio pin
    gpio_isr_handler_add(gpio_num, isr_handler, args);

//    gpio_isr_handler_add(GPIO_RING_IO, gpio_isr_handler, (void*) GPIO_RING_IO); 

    // Tasks can't return and I don't want this one just sittin' on my memory that I PAID FOR and munchin' on mah damn CPU cycles
    vTaskDelete(NULL);
}

void app_main(void)
{
     timeLastPulseUs = esp_timer_get_time();
     timeBeginUsTCP = esp_timer_get_time();
    
     packOutTCP.timingData[0] = 0; packOutTCP.timingData[1] = 0; packOutTCP.timingData[2] = 0; packOutTCP.timingData[3] = 0;
     ccountLastPulseTime = ASM_getCcount();
     ccountLastLCDTime = ASM_getCcount();

     // create gpio mutex
     //keypadDataMutex = xSemaphoreCreateMutex();

     gpio_config_t io_conf = {};	
   
     // gpio config for reading
//    io_conf.intr_type = GPIO_INTR_NEGEDGE;
    io_conf.intr_type = GPIO_INTR_NEGEDGE;
    io_conf.pin_bit_mask = GPIO_RING_SEL;
    io_conf.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpio_config(&io_conf);

    //interrupt of rising edge
//    io_conf.intr_type = GPIO_INTR_NEGEDGE;
    io_conf.intr_type = GPIO_INTR_NEGEDGE;
    //bit mask of the pins, use GPIO4/5 here
    io_conf.pin_bit_mask = GPIO_TIP_SEL;
    //set as input mode
    io_conf.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    //enable pull-up mode
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpio_config(&io_conf);



    (gpioParams[0]).gpio_num = GPIO_TIP_IO;
    (gpioParams[0]).isr_handler = gpio_isr_handler;
    (gpioParams[0]).args = (void*)GPIO_TIP_IO;

    (gpioParams[1]).gpio_num = GPIO_RING_IO;
    (gpioParams[1]).isr_handler = gpio_isr_handler;
    (gpioParams[1]).args = (void*)GPIO_RING_IO;

    xTaskCreatePinnedToCore(init_gpio_isr, "gpio_isr_init", 4096, (void*)(gpioParams), 5, NULL, 0);

    printf("Minimum free heap size: %"PRIu32" bytes\n", esp_get_minimum_free_heap_size());

    // we have set up these GPIO pins in an open drain configuration with an external pull-up resistor, we can only detect falling edges if neither of them are shorted to ground on this end
    gpio_set_level(GPIO_RING_IO, 1);
    gpio_set_level(GPIO_TIP_IO, 1);




    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* This helper function configures Wi-Fi or Ethernet, as selected in menuconfig.
     * Read "Establishing Wi-Fi or Ethernet Connection" section in
     * examples/protocols/README.md for more information about this function.
     */
    ESP_ERROR_CHECK(example_connect());

    // the TCP server should be tied to the second core (core 1 affinity)
    xTaskCreatePinnedToCore(tcp_server_task, "tcp_server", 4096, (void*)AF_INET, 5, NULL, 1);
//    xTaskCreate(tcp_server_task, "tcp_server", 4096, (void*)AF_INET, 5, NULL);

    uint32_t legendOfPrintingVariableOfTime = esp_timer_get_time();

    while (1)
    {
        // critical region, touching memory shared with wifi thread, this is here because it is forbidden for mutexes to be 
	// taken during ISRs
	/*
	if (xSemaphoreTake(keypadDataMutex, portMAX_DELAY) && (keyMemoryTouched == false))
	{
		hn0_shared = hn0_local;
		hn1_shared = hn1_local;
		hn2_shared = hn2_local;
		hn3_shared = hn3_local;
		hn4_shared = hn4_local;
		hn5_shared = hn5_local;
		hn6_shared = hn6_local;
		hn7_shared = hn7_local;

		// use a queue of several frames if we are only going to update our local image data every handful of miliseconds since this task needs to periodically block
		xSemaphoreGive(keypadDataMutex);
	}
	*/
	
	if ((esp_timer_get_time() - legendOfPrintingVariableOfTime) > 1000000)
	{
		// the 65 T state number comes from the delay in between bits (can be cut down...) when the calc is making a handshake request
		// 13 + 4 + 8 + 4 + 4 + 4 + 12 + 4 + 12 = 65
		printf("And I'm still alive... I (slowly) got %d from the calculator... and %ld esp cycles were observed in between handshaking pulses. Current state no is %d, slowreadBits = %d, ringFailCount = %d, tipFailCount = %d\n", slowReflectValue, espCyclesCalcBitBang, currentState, slowReadBits, ringFailCount, tipFailCount);

		for (int index = 0; index < FRAME_BUFFER_SIZE / 2; index++)
		{
			printf("%c%c%c%c%c%c%c%c%c%c%c%c%c%c%c%c\n", 
			(char)((packInTCP.frameBuffer[index].bitField.b7 * 32) + 32), 
			(char)((packInTCP.frameBuffer[index].bitField.b6 * 32) + 32),
			(char)((packInTCP.frameBuffer[index].bitField.b5 * 32) + 32), 
			(char)((packInTCP.frameBuffer[index].bitField.b4 * 32) + 32),
			(char)((packInTCP.frameBuffer[index].bitField.b3 * 32) + 32), 
			(char)((packInTCP.frameBuffer[index].bitField.b2 * 32) + 32),
			(char)((packInTCP.frameBuffer[index].bitField.b1 * 32) + 32), 
			(char)((packInTCP.frameBuffer[index].bitField.b0 * 32) + 32),

			(char)((packInTCP.frameBuffer[index + (FRAME_BUFFER_SIZE / 2)].bitField.b7 * 32) + 32), 
			(char)((packInTCP.frameBuffer[index + (FRAME_BUFFER_SIZE / 2)].bitField.b6 * 32) + 32),
			(char)((packInTCP.frameBuffer[index + (FRAME_BUFFER_SIZE / 2)].bitField.b5 * 32) + 32), 
			(char)((packInTCP.frameBuffer[index + (FRAME_BUFFER_SIZE / 2)].bitField.b4 * 32) + 32),
			(char)((packInTCP.frameBuffer[index + (FRAME_BUFFER_SIZE / 2)].bitField.b3 * 32) + 32), 
			(char)((packInTCP.frameBuffer[index + (FRAME_BUFFER_SIZE / 2)].bitField.b2 * 32) + 32),
			(char)((packInTCP.frameBuffer[index + (FRAME_BUFFER_SIZE / 2)].bitField.b1 * 32) + 32), 
			(char)((packInTCP.frameBuffer[index + (FRAME_BUFFER_SIZE / 2)].bitField.b0 * 32) + 32)
			);

			//memcpy(frameBuffer_circular_buffer[0], packInTCP.frameBuffer, FRAME_BUFFER_SIZE);
		}

		// TODO: remove me, I'm a placeholder
		//byteReceived = true;

		legendOfPrintingVariableOfTime = esp_timer_get_time();
	}

	for (int i = 0; i < FRAME_BUFFER_SIZE; i++)
	{
		
		marioGfx[i][0].bitField.b5 = packInTCP.frameBuffer[i].bitField.b0;
		marioGfx[i][0].bitField.b17 = packInTCP.frameBuffer[i].bitField.b1;
		marioGfx[i][1].bitField.b5 = packInTCP.frameBuffer[i].bitField.b2;
		marioGfx[i][1].bitField.b17 = packInTCP.frameBuffer[i].bitField.b3;
		marioGfx[i][2].bitField.b5 = packInTCP.frameBuffer[i].bitField.b4;
		marioGfx[i][2].bitField.b17 = packInTCP.frameBuffer[i].bitField.b5;
		marioGfx[i][3].bitField.b5 = packInTCP.frameBuffer[i].bitField.b6;
		marioGfx[i][3].bitField.b17 = packInTCP.frameBuffer[i].bitField.b7;
	
		/*
		marioGfx[i][0].bitField.b5 = 0;
		marioGfx[i][0].bitField.b17 = 0;
		marioGfx[i][1].bitField.b5 = 0;
		marioGfx[i][1].bitField.b17 = 0;
		marioGfx[i][2].bitField.b5 = 0;
		marioGfx[i][2].bitField.b17 = 0;
		marioGfx[i][3].bitField.b5 = 0;
		marioGfx[i][3].bitField.b17 = 0;
		*/
/*		
		marioGfx[i][0].bitField.b5 = (i) & 0x01;
		marioGfx[i][0].bitField.b17 = (i >> 1) & 0x01;
		marioGfx[i][1].bitField.b5 = (i >> 2) & 0x01;
		marioGfx[i][1].bitField.b17 = (i >> 3) & 0x01;
		marioGfx[i][2].bitField.b5 = (i >> 4) & 0x01;
		marioGfx[i][2].bitField.b17 = (i >> 5) & 0x01;
		marioGfx[i][3].bitField.b5 = (i >> 6) & 0x01;
		marioGfx[i][3].bitField.b17 = (i >> 7) & 0x01;
*/	
	}
/*
	if ((currentState == 3) && (esp_timer_get_time() - lastTransitionState3 > 16))
	{
		gpio_set_level(GPIO_RING_IO, 1);
		gpio_set_level(GPIO_TIP_IO, 1);

		gpio_set_intr_type(GPIO_TIP_IO, GPIO_INTR_NEGEDGE);
		gpio_set_intr_type(GPIO_RING_IO, GPIO_INTR_NEGEDGE);
		
		firstTime = true;
		currentState = STATE_SLOW_PREREAD;
	}
*/
	vTaskDelay(10 / portTICK_PERIOD_MS);
    }
} 
