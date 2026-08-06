#include <linux/uinput.h>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>
#include <signal.h>
#include <stdio.h>
#include <cstdint>
#include <cstdlib>
#include <chrono>

#include <sys/socket.h>	//socket
#include <arpa/inet.h>	//inet_addr
#include <unistd.h>

int fd;

#define MOUSE_VEL_INIT 5
#define MOUSE_MOV_CAP 15
#define MOUSE_ACC_PERIOD 2
#define MOUSE_PERIOD_MS 200

#define FRAME_BUFFER_SIZE 52
#define PORT 4444


//--------------------------------------------------------------------------------------------------------------------------------
//
// TODO: remove me, this is only here for testing purposes before the Xlib framebuffer capturing is added
//
//--------------------------------------------------------------------------------------------------------------------------------

struct color
{
	uint8_t R, G, B;
};

int XRES, YRES, fileSize, numberOfPaddingBytes, bytesPerRow, imageSize; 

FILE* imageFileHandle;
const int HEADER_SIZE = 122;
uint8_t  *bufferImageTemp;

void get_pixel(int x, int y, color* col)
{
	int basePixelOffset = HEADER_SIZE + (bytesPerRow * ((YRES - 1) - y)) + (x * 4);

	col->B = bufferImageTemp[basePixelOffset];
	col->G = bufferImageTemp[basePixelOffset + 1];
	col->R = bufferImageTemp[basePixelOffset + 2];
}

void parse_header()
{
	XRES = bufferImageTemp[21] << 24 | bufferImageTemp[20] << 16 | bufferImageTemp[19] << 8 | bufferImageTemp[18]; 
	YRES = bufferImageTemp[25] << 24 | bufferImageTemp[24] << 16 | bufferImageTemp[23] << 8 | bufferImageTemp[22];

	printf("XRES is %d and YRES is %d\n", XRES, YRES);

	numberOfPaddingBytes = (4 - ((XRES * 4) % 4)) & 0x03;
	bytesPerRow = (XRES * 4) + numberOfPaddingBytes;
	imageSize = bytesPerRow * YRES;
}

void open_image_file(char *name, uint8_t *bitmap)
{
	imageFileHandle = fopen(name, "rb");
	
	fseek(imageFileHandle, 0, SEEK_END);
	fileSize = ftell(imageFileHandle);
	rewind(imageFileHandle);

	bufferImageTemp = (uint8_t*)malloc(sizeof(uint8_t) * fileSize);
	fread(bufferImageTemp, 1, fileSize, imageFileHandle);

	parse_header();

	color currentColor;

	for (int x = 0; x < XRES; x += 8) // iterate eight pixels at once since it will take that many to construct a single byte in the output buffer
	{
		for (int y = 0; y < YRES; y++)
		{
			uint8_t reassembled = 0;

			for (int c = 0; c < 8; c++)
			{
				get_pixel(x + c, y, &currentColor);

				switch (currentColor.R)
				{
					case 0xFF:
						reassembled |= 0x00 << (7 - c);
						break;

					case 0x00:
						reassembled |= 0x01 << (7 - c);
						break;

					default:
						break;
				}
	
			}		

			if (x < 8)
			{
				//reassembled = y;
				bitmap[y] = reassembled;
			}
			else
			{
				//reassembled = y ^ 0xff;
				bitmap[y + YRES] = reassembled;
			}
		}
	}

	free(bufferImageTemp);
	fclose(imageFileHandle);
}

//--------------------------------------------------------------------------------------------------------------------------------
//
// TODO: remove me, this is only here for testing purposes before the Xlib framebuffer capturing is added
//
//--------------------------------------------------------------------------------------------------------------------------------



struct dataInTCP 
{
	uint8_t buttonData[2];
	double timingData[5];
};

struct dataOutTCP 
{
	uint8_t frameBuffer[FRAME_BUFFER_SIZE];
};


dataInTCP dataGetStruct;
dataOutTCP dataSendStruct;

void emit(int fd, int type, int code, int val)
{
   struct input_event ie;

   ie.type = type;
   ie.code = code;
   ie.value = val;
   /* timestamp values below are ignored */
   ie.time.tv_sec = 0;
   ie.time.tv_usec = 0;

//   printf("code %d, type %d, value %d\n", code, type, val);

   write(fd, &ie, sizeof(ie));
}

void cleanup(int a)
{	

	sleep(1);

	ioctl(fd, UI_DEV_DESTROY);
	close(fd);

	exit(1);
}

// I want this program to not only support keyboard events but also those for the joystick/mouse. Since these two categories of events need to
// be handled differently, this array serves to map key region/bit pairs received from the calculator to uinput key types/codes in a way that stores 
// this additional context in the mapping itself and is simple to edit during runtime

enum keyTypes {T_KEY, T_MPOS, T_MNEG};

int keys[2][16] = 
{
	T_KEY, 4, T_KEY, 5, T_KEY, 6, T_KEY, 7, T_KEY, 8, T_KEY, 8, T_KEY, 8, T_KEY, 8,
	T_KEY, 0, T_KEY, 1, T_KEY, 2, T_MNEG, 10, T_MPOS, 10, T_MNEG, 9, T_MPOS, 9, T_KEY, 3	
};

int typesTable[3] = 
{
	EV_KEY, EV_REL, EV_REL
};

int keyCodes[11] = 
{
	BTN_RIGHT,BTN_LEFT,KEY_SPACE,KEY_R,KEY_S,KEY_A,KEY_D,KEY_W,KEY_I,REL_X,REL_Y
};

int main(int argc , char *argv[])
{
	if (argc < 3)
	{
		printf("Please supply the address of the server and the test input image file as arguments.\n");
		exit(1);
	}

	struct uinput_setup usetup;

	fd = open("/dev/uinput", O_WRONLY | O_NONBLOCK);

	/* enable mouse button left and relative events */
	ioctl(fd, UI_SET_EVBIT, EV_KEY);
	ioctl(fd, UI_SET_KEYBIT, KEY_W);
	ioctl(fd, UI_SET_KEYBIT, KEY_A);
	ioctl(fd, UI_SET_KEYBIT, KEY_S);
	ioctl(fd, UI_SET_KEYBIT, KEY_D);
  	ioctl(fd, UI_SET_KEYBIT, BTN_LEFT);
   	ioctl(fd, UI_SET_KEYBIT, BTN_RIGHT);
	ioctl(fd, UI_SET_KEYBIT, KEY_I);
	ioctl(fd, UI_SET_KEYBIT, KEY_R);
	ioctl(fd, UI_SET_KEYBIT, KEY_SPACE);

	ioctl(fd, UI_SET_EVBIT, EV_REL);
	ioctl(fd, UI_SET_RELBIT, REL_X);
	ioctl(fd, UI_SET_RELBIT, REL_Y);

	memset(&usetup, 0, sizeof(usetup));
	usetup.id.bustype = BUS_USB;
	usetup.id.vendor = 0x1234; /* sample vendor */
	usetup.id.product = 0x5678; /* sample product */
	strcpy(usetup.name, "Example device");

	ioctl(fd, UI_DEV_SETUP, &usetup);
	ioctl(fd, UI_DEV_CREATE);

	sleep(1);

	signal(SIGINT, cleanup);


	int espSocketFileDesc = socket(AF_INET, SOCK_STREAM, 0);
	struct sockaddr_in espServer;

	open_image_file(argv[2], dataSendStruct.frameBuffer);

	for (int bytePair = 0; bytePair < FRAME_BUFFER_SIZE / 2; bytePair++)
		printf("%c%c%c%c%c%c%c%c%c%c%c%c%c%c%c%c\n",
			(char)((((dataSendStruct.frameBuffer[bytePair] >> 7) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair] >> 6) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair] >> 5) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair] >> 4) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair] >> 3) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair] >> 2) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair] >> 1) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair] >> 0) & 0x01) * 32) + 32),

			(char)((((dataSendStruct.frameBuffer[bytePair + (FRAME_BUFFER_SIZE / 2)] >> 7) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair + (FRAME_BUFFER_SIZE / 2)] >> 6) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair + (FRAME_BUFFER_SIZE / 2)] >> 5) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair + (FRAME_BUFFER_SIZE / 2)] >> 4) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair + (FRAME_BUFFER_SIZE / 2)] >> 3) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair + (FRAME_BUFFER_SIZE / 2)] >> 2) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair + (FRAME_BUFFER_SIZE / 2)] >> 1) & 0x01) * 32) + 32),
			(char)((((dataSendStruct.frameBuffer[bytePair + (FRAME_BUFFER_SIZE / 2)] >> 0) & 0x01) * 32) + 32)
		      );


	espServer.sin_addr.s_addr = inet_addr(argv[1]);
	espServer.sin_family = AF_INET;
	espServer.sin_port = htons(PORT);
	
	//Connect to remote server
	connect(espSocketFileDesc, (sockaddr *)&espServer, sizeof(espServer));



	int mouseMov = MOUSE_VEL_INIT, mouseMovApp = MOUSE_VEL_INIT;
	bool mouseHeld;
	std::chrono::high_resolution_clock::time_point lastMouseInactiveTime = std::chrono::high_resolution_clock::now();
	std::chrono::duration<double, std::milli> timeMouseHeld;

	std::chrono::high_resolution_clock::time_point lastMarioTime = std::chrono::high_resolution_clock::now();
	std::chrono::duration<double, std::milli> itsMarioTime;

	while (1)
	{	

		// debug scroll mario graphic
		itsMarioTime = std::chrono::high_resolution_clock::now() - lastMarioTime;
		if (itsMarioTime.count() > 250)
		{
			uint8_t tempLeft[2], tempRight[2], marioIndex = 0;
			tempLeft[0] = dataSendStruct.frameBuffer[(FRAME_BUFFER_SIZE / 2) - 1];
			tempRight[0] = dataSendStruct.frameBuffer[FRAME_BUFFER_SIZE - 1];

			for (int i = 0; i < FRAME_BUFFER_SIZE / 2; i++)
			{
				tempLeft[marioIndex ^ 1] = dataSendStruct.frameBuffer[i];
				dataSendStruct.frameBuffer[i] = tempLeft[marioIndex];

				tempRight[marioIndex ^ 1] = dataSendStruct.frameBuffer[i + (FRAME_BUFFER_SIZE / 2)];
				dataSendStruct.frameBuffer[i + (FRAME_BUFFER_SIZE / 2)] = tempRight[marioIndex];

				marioIndex ^= 1;
			}

			lastMarioTime = std::chrono::high_resolution_clock::now();
		}

		recv(espSocketFileDesc, (void*)(&dataGetStruct), sizeof(dataInTCP), 0);
		send(espSocketFileDesc, (void*)(&dataSendStruct), sizeof(dataOutTCP), 0);

		printf("All times are in us: min TCP time: %f, max TCP time: %f, mean TCP time: %f, last reported pulse time: %f, calc clock speed in Mhz: %f\n", 
		dataGetStruct.timingData[0], dataGetStruct.timingData[1], dataGetStruct.timingData[2], dataGetStruct.timingData[3]), dataGetStruct.timingData[4];

		printf("first regions bits %X, second region bits %X\n", dataGetStruct.buttonData[0], dataGetStruct.buttonData[1]);

		mouseHeld = false;

		for (int j = 0; j < 2; j++)
		{
			for (int i = 0; i < 8; i++)
			{
				int type = keys[j][(i << 1)], 
				    code = keyCodes[keys[j][(i << 1) + 1]], 
				    value;

				mouseMovApp = mouseMov;
				
				// different types of input types can be handled differently this way 
				// (mouse/joystick input might potentially be given Halo-style analog input acceleration)

				switch (type)
				{
					case T_KEY:
						value = (dataGetStruct.buttonData[j] >> i) & 0x01;
						break;

					case T_MNEG:
						mouseMovApp *= -1;
					case T_MPOS:
						if ((dataGetStruct.buttonData[j] >> i) & 0x01 == 1)
						{
							value = mouseMovApp;
							mouseHeld = true;
						}
						else
							value = 0;	
						break;

					default:
						break;
				}

				type = typesTable[type];

				 emit(fd, type, code, value); emit(fd, EV_SYN, SYN_REPORT, 0);
			}
		}

		if (mouseHeld)
		{	
			timeMouseHeld = std::chrono::high_resolution_clock::now() - lastMouseInactiveTime;

			printf("time held: %d\n", timeMouseHeld.count() / 1000);

			mouseMov = (timeMouseHeld.count() / MOUSE_PERIOD_MS) * MOUSE_ACC_PERIOD;
		}
		else
		{
			mouseMov = MOUSE_VEL_INIT;
			
			printf("mouse event ended\n");

			lastMouseInactiveTime = std::chrono::high_resolution_clock::now();
		}

		if (mouseMov > MOUSE_MOV_CAP)
			mouseMov = MOUSE_MOV_CAP;
	
		printf("\n");
	}
}
