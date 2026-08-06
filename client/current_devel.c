/* gpio example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/


#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "driver/gpio.h"
#include "rom/gpio.h"

#include "esp_log.h"
#include "esp_system.h"

#include <driver/soc.h>
#include <driver/rtc.h>


#include <sys/param.h>

#include "esp_netif.h"
#include "esp_event.h"
#include "protocol_examples_common.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/sys.h"
#include <lwip/netdb.h>
#include <math.h>



#include "driver/hw_timer.h"



#define CCOUNT_MAX 4294967295

#if CONFIG_ESP8266_DEFAULT_CPU_FREQ_MHZ == 160
uint32_t numCyclesDelay1 = 1173;
#else
uint32_t numCyclesDelay1 = 586;
#endif


static const char *TAG = "linkport";

#define PORT 4444

bool byteReceived = false;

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

union dataField32Union hn0, hn1, hn2, hn3, hn4, hn5, hn6, hn7;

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

union dataField8Union outBytes[8];

uint32_t lastPulseTime, rtcPeriod;

uint8_t currentRegion = 0;

uint32_t uSecondFrameGap = 0, uSecondPulseGap = 0, uSecondTcpTime = 9001;

static void tcp_server_task(void *pvParameters)
{
    char rx_buffer[128];
    char addr_str[128];
    int addr_family;
    int ip_protocol;

    while (1) {

        struct sockaddr_in destAddr;
        destAddr.sin_addr.s_addr = htonl(INADDR_ANY);
        destAddr.sin_family = AF_INET;
        destAddr.sin_port = htons(PORT);
        addr_family = AF_INET;
        ip_protocol = IPPROTO_IP;
        inet_ntoa_r(destAddr.sin_addr, addr_str, sizeof(addr_str) - 1);

        int listen_sock = socket(addr_family, SOCK_STREAM, ip_protocol);
        if (listen_sock < 0) {
            ESP_LOGE(TAG, "Unable to create socket: errno %d", errno);
            break;
        }
        ESP_LOGI(TAG, "Socket created");

        int err = bind(listen_sock, (struct sockaddr *)&destAddr, sizeof(destAddr));
        if (err != 0) {
            ESP_LOGE(TAG, "Socket unable to bind: errno %d", errno);
            break;
        }
        ESP_LOGI(TAG, "Socket binded");

        err = listen(listen_sock, 1);
        if (err != 0) {
            ESP_LOGE(TAG, "Error occured during listen: errno %d", errno);
            break;
        }
        ESP_LOGI(TAG, "Socket listening");

        struct sockaddr_in sourceAddr;

	uint addrLen = sizeof(sourceAddr);
        int sock = accept(listen_sock, (struct sockaddr *)&sourceAddr, &addrLen);
        if (sock < 0) {
            ESP_LOGE(TAG, "Unable to accept connection: errno %d", errno);
            break;
        }
        ESP_LOGI(TAG, "Socket accepted");

        while (1) {	

		if (byteReceived)
		{
		//system_get_rtc_time this line, as is, was left in accidently and somehow didn't keep the program from compiling

		outBytes[0].bitField.b0 = hn0.bitField.b0;
		outBytes[0].bitField.b1 = hn0.bitField.b2;
		outBytes[0].bitField.b2 = hn1.bitField.b0;
		outBytes[0].bitField.b3 = hn1.bitField.b2;
		outBytes[0].bitField.b4 = hn2.bitField.b0;
		outBytes[0].bitField.b5 = hn2.bitField.b2;
		outBytes[0].bitField.b6 = hn3.bitField.b0;
		outBytes[0].bitField.b7 = hn3.bitField.b2;

		outBytes[1].bitField.b0 = hn4.bitField.b0;
		outBytes[1].bitField.b1 = hn4.bitField.b2;
		outBytes[1].bitField.b2 = hn5.bitField.b0;
		outBytes[1].bitField.b3 = hn5.bitField.b2;
		outBytes[1].bitField.b4 = hn6.bitField.b0;
		outBytes[1].bitField.b5 = hn6.bitField.b2;
		outBytes[1].bitField.b6 = hn7.bitField.b0;
		outBytes[1].bitField.b7 = hn7.bitField.b2;
	//		outBytes[0].readVal = currentRegion;

		// least significant byte of the last detected interframe gap (16 bits)
		outBytes[2].readVal = (uSecondFrameGap) & 0xFF;

		// most significant byte of the last detected interframe gap (16 bits)
		outBytes[3].readVal = (uSecondFrameGap >> 8) & 0xFF;

		// least significant byte of the last detected tcp event time (16 bits)
		outBytes[4].readVal = (uSecondTcpTime) & 0xFF;

		// most significant byte of the last detected tcp event time (16 bits)
		outBytes[5].readVal = (uSecondTcpTime >> 8) & 0xFF;

		// least significant byte of the last detected pulse gap (16 bits)
		outBytes[6].readVal = (uSecondPulseGap) & 0xFF;

		// most significant byte of the last detected pulse gap (16 bits)
		outBytes[7].readVal = (uSecondPulseGap >> 8) & 0xFF;

		uint32_t tcpStartTime = rtc_time_get();

		int err = send(sock, (void*)(&outBytes), 8, 0);

		uSecondTcpTime = (rtc_time_get() - tcpStartTime) * rtcPeriod;

		if (err < 0) {
			ESP_LOGE(TAG, "Error occured during sending: errno %d", errno);
			break;
		}

			byteReceived = false;	
		}

		vTaskDelay(10 / portTICK_RATE_MS);		
	}

        if (sock != -1) {
            ESP_LOGE(TAG, "Shutting down socket and restarting...");
            shutdown(sock, 0);
            close(sock);
        }
    }
    vTaskDelete(NULL);
}

// credit for routine:
// https://sub.nanona.fi/esp8266/timing-and-ticks.html
static inline uint32_t asm_ccount(void)
{
	uint32_t r;
	asm volatile("rsr %0, ccount" : "=r"(r));
	return r;
}

/**
 * Brief:
 * This test code shows how to configure gpio and how to use gpio interrupt.
 *
 * GPIO status:
 * GPIO15: output
 * GPIO16: output
 * GPIO4:  input, pulled up, interrupt from rising edge and falling edge
 * GPIO5:  input, pulled up, interrupt from rising edge.
 *
 * Test:
 * Connect GPIO15 with GPIO4
 * Connect GPIO16 with GPIO5
 * Generate pulses on GPIO15/16, that triggers interrupt on GPIO4/5
 *
 */

#define GPIO_INPUT_IO_0     0
#define GPIO_INPUT_PIN_SEL  (1ULL<<GPIO_INPUT_IO_0) 

#define GPIO_OUTPUT_IO_1    2
#define GPIO_OUTPUT_PIN_SEL  (1ULL << GPIO_OUTPUT_IO_1)

#define TEST_ONE_SHOT    false        // testing will be done without auto reload (one-shot)
#define TEST_RELOAD      true         // testing will be done with auto reload

static xQueueHandle gpio_evt_queue = NULL;

gpio_config_t io_conf;

void hw_timer_callback(void *arg)
{
	int curFrameGap = (rtc_time_get() - lastPulseTime) * rtcPeriod;

	if (curFrameGap > 200)
		uSecondFrameGap = curFrameGap;
	if (curFrameGap < 200)
		uSecondPulseGap = curFrameGap;

//	if ((rtc_time_get() - lastPulseTime) * rtcPeriod >= 300)
//		currentRegion = 0;
}

static void IRAM_ATTR gpio_isr_handler(void *arg)
{
    uint32_t ccountStart, ccountNow, duration;

    gpio_set_intr_type(GPIO_INPUT_IO_0, GPIO_INTR_DISABLE); // While interrupts are disabled any interrupt-enabled GPIO will only report a read ONCE and NEVERMORE without this line
//    taskENTER_CRITICAL();
    taskDISABLE_INTERRUPTS();

    os_delay_us(1);
    uint32_t curPulseTime = rtc_time_get();
    uint32_t currentFrameGap = (curPulseTime - lastPulseTime) * rtcPeriod;
    lastPulseTime = curPulseTime;

    if (currentFrameGap > 200)
	uSecondFrameGap = currentFrameGap;
    else
	uSecondPulseGap = currentFrameGap;


   if (currentRegion == 0)
   {
	  hn0.readVal = gpio_input_get();
	  os_delay_us(7);
/*
	  duration = 0; ccountStart = asm_ccount();
	  while (duration < numCyclesDelay1)
	  {
		ccountNow = asm_ccount();
		if (ccountNow < ccountStart)
			duration = ccountNow + (CCOUNT_MAX - ccountStart);
		else
			duration = ccountNow - ccountStart;
	  }
*/
	  hn1.readVal = gpio_input_get();
	  os_delay_us(7);
/*
	  duration = 0; ccountStart = asm_ccount();
	  while (duration < numCyclesDelay1)
	  {
		ccountNow = asm_ccount();
		if (ccountNow < ccountStart)
			duration = ccountNow + (CCOUNT_MAX - ccountStart);
		else
			duration = ccountNow - ccountStart;
	  }
*/
	  hn2.readVal = gpio_input_get();
	  os_delay_us(7);
/*	  
	  duration = 0; ccountStart = asm_ccount();
	  while (duration < numCyclesDelay1)
	  {
		ccountNow = asm_ccount();
		if (ccountNow < ccountStart)
			duration = ccountNow + (CCOUNT_MAX - ccountStart);
		else
			duration = ccountNow - ccountStart;
	  }
*/
	  hn3.readVal = gpio_input_get();
//	  os_delay_us(7);

	  currentRegion = 1;
	  byteReceived = false;
   }
   else if (currentRegion == 1)
   {
	  hn4.readVal = gpio_input_get();
	  os_delay_us(7);
/*
	  duration = 0; ccountStart = asm_ccount();
	  while (duration < numCyclesDelay1)
	  {
		ccountNow = asm_ccount();
		if (ccountNow < ccountStart)
			duration = ccountNow + (CCOUNT_MAX - ccountStart);
		else
			duration = ccountNow - ccountStart;
	  }
*/
	  hn5.readVal = gpio_input_get();
	  os_delay_us(7);
/*
	  duration = 0; ccountStart = asm_ccount();
	  while (duration < numCyclesDelay1)
	  {
		ccountNow = asm_ccount();
		if (ccountNow < ccountStart)
			duration = ccountNow + (CCOUNT_MAX - ccountStart);
		else
			duration = ccountNow - ccountStart;
	  }
*/
	  hn6.readVal = gpio_input_get();
	  os_delay_us(7);
/*	    
	  duration = 0; ccountStart = asm_ccount();
	  while (duration < numCyclesDelay1)
	  {
		ccountNow = asm_ccount();
		if (ccountNow < ccountStart)
			duration = ccountNow + (CCOUNT_MAX - ccountStart);
		else
			duration = ccountNow - ccountStart;
	  }
*/
	  hn7.readVal = gpio_input_get();

	  byteReceived = true;
	  currentRegion = 0;
   }

    taskENABLE_INTERRUPTS();
    gpio_set_intr_type(GPIO_INPUT_IO_0, GPIO_INTR_POSEDGE);
}

void app_main(void)
{ 

    vTaskDelay(10 / portTICK_RATE_MS);

    lastPulseTime = rtc_time_get();
    rtcPeriod = pm_rtc_clock_cali_proc();

    // gpio config for writing
    /*
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = GPIO_OUTPUT_PIN_SEL;
    io_conf.pull_down_en = 0;
    io_conf.pull_up_en = 0;
    gpio_config(&io_conf);
    */


    
    // gpio config for reading
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.pin_bit_mask = GPIO_OUTPUT_PIN_SEL;
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pull_up_en = 1;
    gpio_config(&io_conf);
    


    //interrupt of rising edge
    io_conf.intr_type = GPIO_INTR_POSEDGE;
    //bit mask of the pins, use GPIO4/5 here
    io_conf.pin_bit_mask = GPIO_INPUT_PIN_SEL;
    //set as input mode
    io_conf.mode = GPIO_MODE_INPUT;
    //enable pull-up mode
    io_conf.pull_up_en = 1;
    gpio_config(&io_conf);

    //change gpio intrrupt type for one pin
    gpio_set_intr_type(GPIO_INPUT_IO_0, GPIO_INTR_POSEDGE);
    //install gpio isr service
    gpio_install_isr_service(0);
    //hook isr handler for specific gpio pin
    gpio_isr_handler_add(GPIO_INPUT_IO_0, gpio_isr_handler, (void *) GPIO_INPUT_IO_0);



//    hw_timer_init(hw_timer_callback, NULL); 
//    hw_timer_alarm_us(11, TEST_ONE_SHOT);



    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(example_connect());

    xTaskCreate(tcp_server_task, "tcp_server", 4096, NULL, 2, NULL);

/*
    while(1)
    {
	vTaskDelay(1 / portTICK_RATE_MS);
    }
*/
}
