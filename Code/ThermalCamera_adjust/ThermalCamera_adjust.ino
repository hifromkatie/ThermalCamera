#include "DFRobot_GDL.h"
#include <Adafruit_MLX90640.h>

#define TFT_DC  D8
#define TFT_CS  D10
#define TFT_RST D9

#define SCREEN_WIDTH 480
#define SCREEN_HEIGHT 320
#define CAMERA_WIDTH 32
#define CAMERA_HEIGHT 24
//#define LEFT_BORDER 32
#define LEFT_BORDER 64 

int minTempArray[5] = {0,10,20,30,50};
int minTempPos = 0;
int maxTempArray[5] = {10,30,50,70,100};
int maxTempPos = 4;

const int tempUpperPin = 7;
const int tempLowerPin = 6;


DFRobot_ILI9488_320x480_HW_SPI screen(/*dc=*/TFT_DC,/*cs=*/TFT_CS,/*rst=*/TFT_RST);
Adafruit_MLX90640 t_cam;
float frame[32*24]; //buffer for full frame of temperatures


/*
 *User-selectable macro definition color
 *COLOR_RGB565_BLACK   COLOR_RGB565_NAVY    COLOR_RGB565_DGREEN   COLOR_RGB565_DCYAN 
 *COLOR_RGB565_MAROON  COLOR_RGB565_PURPLE  COLOR_RGB565_OLIVE    COLOR_RGB565_LGRAY     
 *COLOR_RGB565_DGRAY   COLOR_RGB565_BLUE    COLOR_RGB565_GREEN    COLOR_RGB565_CYAN  
 *COLOR_RGB565_RED     COLOR_RGB565_MAGENTA COLOR_RGB565_YELLOW   COLOR_RGB565_ORANGE           
 *COLOR_RGB565_WHITE   
 */

const uint16_t temperatureColors[] = {0x480F,
0x400F,0x400F,0x400F,0x4010,0x3810,0x3810,0x3810,0x3810,0x3010,0x3010,
0x3010,0x2810,0x2810,0x2810,0x2810,0x2010,0x2010,0x2010,0x1810,0x1810,
0x1811,0x1811,0x1011,0x1011,0x1011,0x0811,0x0811,0x0811,0x0011,0x0011,
0x0011,0x0011,0x0011,0x0031,0x0031,0x0051,0x0072,0x0072,0x0092,0x00B2,
0x00B2,0x00D2,0x00F2,0x00F2,0x0112,0x0132,0x0152,0x0152,0x0172,0x0192,
0x0192,0x01B2,0x01D2,0x01F3,0x01F3,0x0213,0x0233,0x0253,0x0253,0x0273,
0x0293,0x02B3,0x02D3,0x02D3,0x02F3,0x0313,0x0333,0x0333,0x0353,0x0373,
0x0394,0x03B4,0x03D4,0x03D4,0x03F4,0x0414,0x0434,0x0454,0x0474,0x0474,
0x0494,0x04B4,0x04D4,0x04F4,0x0514,0x0534,0x0534,0x0554,0x0554,0x0574,
0x0574,0x0573,0x0573,0x0573,0x0572,0x0572,0x0572,0x0571,0x0591,0x0591,
0x0590,0x0590,0x058F,0x058F,0x058F,0x058E,0x05AE,0x05AE,0x05AD,0x05AD,
0x05AD,0x05AC,0x05AC,0x05AB,0x05CB,0x05CB,0x05CA,0x05CA,0x05CA,0x05C9,
0x05C9,0x05C8,0x05E8,0x05E8,0x05E7,0x05E7,0x05E6,0x05E6,0x05E6,0x05E5,
0x05E5,0x0604,0x0604,0x0604,0x0603,0x0603,0x0602,0x0602,0x0601,0x0621,
0x0621,0x0620,0x0620,0x0620,0x0620,0x0E20,0x0E20,0x0E40,0x1640,0x1640,
0x1E40,0x1E40,0x2640,0x2640,0x2E40,0x2E60,0x3660,0x3660,0x3E60,0x3E60,
0x3E60,0x4660,0x4660,0x4E60,0x4E80,0x5680,0x5680,0x5E80,0x5E80,0x6680,
0x6680,0x6E80,0x6EA0,0x76A0,0x76A0,0x7EA0,0x7EA0,0x86A0,0x86A0,0x8EA0,
0x8EC0,0x96C0,0x96C0,0x9EC0,0x9EC0,0xA6C0,0xAEC0,0xAEC0,0xB6E0,0xB6E0,
0xBEE0,0xBEE0,0xC6E0,0xC6E0,0xCEE0,0xCEE0,0xD6E0,0xD700,0xDF00,0xDEE0,
0xDEC0,0xDEA0,0xDE80,0xDE80,0xE660,0xE640,0xE620,0xE600,0xE5E0,0xE5C0,
0xE5A0,0xE580,0xE560,0xE540,0xE520,0xE500,0xE4E0,0xE4C0,0xE4A0,0xE480,
0xE460,0xEC40,0xEC20,0xEC00,0xEBE0,0xEBC0,0xEBA0,0xEB80,0xEB60,0xEB40,
0xEB20,0xEB00,0xEAE0,0xEAC0,0xEAA0,0xEA80,0xEA60,0xEA40,0xF220,0xF200,
0xF1E0,0xF1C0,0xF1A0,0xF180,0xF160,0xF140,0xF100,0xF0E0,0xF0C0,0xF0A0,
0xF080,0xF060,0xF040,0xF020,0xF800,};

void setup() {
  Serial.begin(115200);
  screen.begin();
  screen.setRotation(1);
  screen.fillScreen(COLOR_RGB565_BLACK);
  Serial.println("Setting up thermal Sensor");
  if (! t_cam.begin(MLX90640_I2CADDR_DEFAULT, &Wire)){
    Serial.println("Thermal Sensor not found");
    screen.setCursor(5,5);
    screen.setTextColor(0xFFFF);
    screen.setTextSize(2);
    screen.println("Thermal Sensor not found");
    delayMicroseconds(5000);
  }
  //t_cam.setMode(MLX90640_INTERLEAVED);
  t_cam.setMode(MLX90640_CHESS);
  t_cam.setResolution(MLX90640_ADC_18BIT);
  t_cam.setRefreshRate(MLX90640_2_HZ);

  pinMode(tempUpperPin, INPUT_PULLUP);
  pinMode(tempLowerPin, INPUT_PULLUP);

}

void draw_bar(float aTemp){
  Serial.println("Draw side bar");
  screen.setCursor(20,5);
  screen.setTextColor(0xFFFF);
  screen.setTextSize(3);
  screen.fillRect(0,0, LEFT_BORDER, 32, temperatureColors[0]);
  //screen.print("Min: ");
  screen.println(minTempArray[minTempPos]);
  screen.setCursor(6,320-33+5);
  screen.fillRect(0,320-33, LEFT_BORDER, 33, temperatureColors[254]);
  //screen.print("Max: ");
  screen.println(maxTempArray[maxTempPos]);
  for (int i =0; i<255; i++){
    screen.fillRect(0,32+i, LEFT_BORDER, 1, temperatureColors[i]);
  }
  Serial.print(aTemp);
  Serial.println(" degC");
  if (aTemp>=minTempArray[minTempPos] and aTemp<=maxTempArray[maxTempPos]){
    uint8_t tempLookup= map(aTemp, minTempArray[minTempPos], maxTempArray[maxTempPos], 0, 255);
    tempLookup = constrain(tempLookup, 0, 255);
    screen.drawLine(0, 32+tempLookup, LEFT_BORDER, 32+tempLookup, 0x0000);


  }

}

void loop(){
  int result = 0;
  if (t_cam.getFrame(frame) != 0) {
    Serial.println("Failed to get frame");
    screen.setCursor(5,25);
    screen.setTextColor(0xFFFF);
    screen.setTextSize(2);
    screen.println("No data from Thermal Sensor");
    return;
  }

  float ambientTemp= t_cam.getTa(false);
  draw_bar(ambientTemp);

  for (uint8_t h=0; h<24; h++) {
    for (uint8_t w=0; w<32; w++) {
      float t = frame[h*32 + w];

      if (t<minTempArray[minTempPos]){
        t=minTempArray[minTempPos];
      }else if (t>maxTempArray[maxTempPos]) {
        t=maxTempArray[maxTempPos];
      }

      uint8_t tempLookup= map(t, minTempArray[minTempPos], maxTempArray[maxTempPos], 0, 255);
      tempLookup = constrain(tempLookup, 0, 255);

      //screen.fillRect((w*13)+LEFT_BORDER, (h*13) , 13, 13, temperatureColors[tempLookup]);
      screen.fillRect((w*13)+LEFT_BORDER, SCREEN_HEIGHT-(h*13)-16, 13, 13, temperatureColors[tempLookup]);
      
    }
  }

  if (digitalRead(tempUpperPin) == LOW){
    if (maxTempPos < 4){
      maxTempPos = maxTempPos +1;
    }else{
      maxTempPos = 0;
    }
  }
  if (digitalRead(tempLowerPin) == LOW){
    if ((minTempArray[minTempPos+1]) < maxTempArray[maxTempPos]){
      if (minTempPos < 4){
        minTempPos = minTempPos +1;
      }else{
        minTempPos = 0;
      }
    }else{
      minTempPos = 0;
    } 
  }
}