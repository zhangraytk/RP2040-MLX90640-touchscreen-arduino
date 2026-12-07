/*
 Huge thank you to Uspizig for offering this library that I have modified for TFT_eSPI: https://github.com/Uspizig/MLX90640
 Has to be Library, TFT_eSPI Rev 2.5.43
 The latest does not work

*/
#include <Arduino.h>
#include <FreeRTOS.h>
#include <task.h>
#include <TFT_eSPI.h> 
#include <SPI.h>
#include <Wire.h>
#include <EEPROM.h>
#include <atomic>
#include "pico/mutex.h"
#include "ThermalFrame.h"

#include "pico/stdlib.h"
#include "hardware/rtc.h"
#include "hardware/pll.h"
#include "hardware/clocks.h"
#include "hardware/xosc.h"
// #include "hardware/rosc.h"
#include "hardware/regs/io_bank0.h"
// For __wfi
#include "hardware/sync.h"
// For scb_hw so we can enable deep sleep
#include "hardware/structs/scb.h"


#include "MLX90640_API.h"
#include "MLX90640_I2C_Driver.h"
#include "CST816T.h"
#include "kalman_filter.h"
#include "BilinearInterpolation.h"

#define TA_SHIFT 8 //Default shift for MLX90640 in open air
#define MLX_VDD  11
#define MLX_SDA  12
#define MLX_SCL  13

#define TOUCH_SDA 2
#define TOUCH_SCL 3
#define TOUCH_RST -1

#define BAT_ADC  26
#define SCREEN_BL_PIN 4
#define SCREEN_VDD 5

#define SCREEN_ROTATION 1
#define CURSOR_SIZE 2

// #define DRAW_BLOCKS // 使用方块来绘制热力图
// #define DRAW_PIXELS  // 使用像素来绘制
#define DRAW_PIXELS_DMA  // 使用DMA来绘制

#define KALMAN  // 使用 卡尔曼滤波器
// #define SERIAL1_DEBUG  


#if defined(KALMAN)
#include "kalman_filter.h"
const static float init_P = 0.1;
const static float init_G = 0.0;
const static float init_O = 26;

static KFPTypeS kfpVar3Array[768];  // 卡尔曼滤波器变量数组
// 初始化卡尔曼滤波器数组的函数
void KalmanArrayInit() {
    // 循环遍历数组中的每个元素
    for (int i = 0; i < 768; ++i) {
        // 初始化每个元素
        kfpVar3Array[i] = (KFPTypeS){
         init_P,     //估算协方差. 初始化值为 0.02
         init_G,     //卡尔曼增益. 初始化值为 0
         init_O    //卡尔曼滤波器输出. 初始化值为 0
        };
    }
}

#endif

#define _SCALE 9
#define BTN_LONG_PUSH_T 1000
#define TOUCH_LONG_PUSH_T 200
#define uS_TO_S_FACTOR 1000000ULL  /* Conversion factor for micro seconds to seconds */
#define TIME_TO_SLEEP  5        /* Time ESP32 will go to sleep (in seconds) */


const int buttonPin1 = 24;
const int buttonPin2 = -1; 


bool buttonState1 = 1;  
bool buttonState2 = 1;  

const byte MLX90640_address = 0x33;
static int mlx90640To_buffer[768];
static ThermalFrame currentTemperature;
static ThermalFrame displayTemperature;
static bool temperaturePublished = false;

enum class SensorStage : int {
   Ready, Starting, NoAck, ReadCalibration, InvalidCalibration, SetRate,
   ReadFrame, Ambient, Subpages, InvalidPixels
};

static std::atomic<int> sensorStatus{static_cast<int>(SensorStage::Starting)};
static std::atomic<int> sensorDetail{0};

static bool sensorFailure(SensorStage stage, int detail = 0) {
   sensorDetail.store(detail, std::memory_order_relaxed);
   sensorStatus.store(static_cast<int>(stage), std::memory_order_release);
   return false;
}

static const char* sensorStageLabel(SensorStage stage) {
   switch (stage) {
      case SensorStage::Ready: return "OK";
      case SensorStage::Starting: return "Starting";
      case SensorStage::NoAck: return "I2C 0x33 no reply";
      case SensorStage::ReadCalibration: return "EEPROM read";
      case SensorStage::InvalidCalibration: return "EEPROM calibration";
      case SensorStage::SetRate: return "Sensor refresh rate";
      case SensorStage::ReadFrame: return "Sensor frame read";
      case SensorStage::Ambient: return "Invalid ambient data";
      case SensorStage::Subpages: return "Missing subpage mask";
      case SensorStage::InvalidPixels: return "Invalid sensor pixels";
   }
   return "Unknown";
}
auto_init_mutex(temperatureMutex);

static bool readTemperature(ThermalFrame& result) {
   mutex_enter_blocking(&temperatureMutex);
   bool valid = temperaturePublished;
   if (valid) result = currentTemperature;
   mutex_exit(&temperatureMutex);
   return valid && millis() - result.capturedAt < 1500;
}

paramsMLX90640 mlx90640;

#if defined(DRAW_PIXELS)
static uint16_t heat_bitmap[32*_SCALE * 24*_SCALE] = {}; // rgb56556形式的内存，用于存储要渲染的图像
#endif

uint16_t test_points[5][2];
int brightness = 100;

int R_colour, G_colour, B_colour;            
// int i, j;                                    
float T_max, T_min, T_avg;                            
float T_center;  
int max_x, max_y, min_x, min_y;

float bat_v;

bool touch_updated = false;

std::atomic<bool> power_on{true};  // 是否开机
std::atomic<bool> freeze{false};  // 暂停画面
bool show_local_temp_flag = true;  // 是否显示点测温
bool clear_local_temp = false;     // 点测温清除

bool use_upsample = true;  // 是否上采样

TFT_eSPI tft = TFT_eSPI();  
CST816T touch(TOUCH_SDA, TOUCH_SCL, TOUCH_RST, -1);	// sda, scl, rst, irq

int diffx, diffy;

// ===============================
// ===== determine the colour ====
// ===============================
void getColour(int j)
   {
    if (j >= 0 && j < 30)
       {
        R_colour = 0;
        G_colour = 0;
        B_colour = 20 + 4 * j;
       }
    
    if (j >= 30 && j < 60)
       {
        R_colour = 4 * (j - 30);
        G_colour = 0;
        B_colour = 140 - 2 * (j - 30);
       }

    if (j >= 60 && j < 90)
       {
        R_colour = 120 + 4 * (j - 60);
        G_colour = 0;
        B_colour = 80 - 2 * (j - 60);
       }

    if (j >= 90 && j < 120)
       {
        R_colour = 255;
        G_colour = 0 + 2 * (j - 90);
        B_colour = 10 - (j - 90) / 3;
       }

    if (j >= 120 && j < 150)
       {
        R_colour = 255;
        G_colour = 60 + 175 * (j - 120) / 30;
        B_colour = 0;
       }

    if (j >= 150 && j <= 180)
       {
        R_colour = 255;
        G_colour = 235 + (j - 150) * 20 / 30;
        B_colour = 0 + 85 * (j - 150) / 10;
       }
}

void print_bitmap(int x, int y, uint16_t * data){
   
   for(int i=0; i<y; i++){
      for(int j=0; j<x; j++){
         Serial.print(data[i*j]);
         Serial.print(" ");
      }
      Serial.print("\n");
   }
   Serial.print("\n\n");
}

//Returns true if the MLX90640 is detected on the I2C bus
boolean isConnected()
   {
    Wire.beginTransmission((uint8_t)MLX90640_address);
    if (Wire.endTransmission() != 0){return (false);}
    return (true);
   }   

// 绘制十字
void draw_cross(int x, int y, int len){
   tft.drawLine(x - len/2, y, x + len/2, y, tft.color565(255, 255, 255));
   tft.drawLine(x, y-len/2, x, y+len/2,  tft.color565(255, 255, 255));

   tft.drawLine(x - len/4, y, x + len/4, y, tft.color565(0, 0, 0));
   tft.drawLine(x, y-len/4, x, y+len/4,  tft.color565(0, 0, 0));
}

// 点测温功能
void show_local_temp(int x, int y){
   draw_cross(x, y, 10);
   const float temp_xy = displayTemperature.pixels[displayedPixelIndex(x, y, _SCALE)];
   int shift_x, shift_y;
   if (x<140){shift_x=10;} else {shift_x=-40;}
   if (y<120){shift_y=10;} else {shift_y=-10;}
   tft.setTextSize(CURSOR_SIZE);
   tft.setCursor(x+shift_x, y+shift_y);
   tft.printf("%.2f", temp_xy);
}  

#if defined(DRAW_BLOCKS)
void draw_heat_image(bool re_mapcolor=true){
   tft.setRotation(3);
   for (int i = 0 ; i < 24 ; i++){
   for (int j = 0; j < 32; j++){
      if (re_mapcolor) {mlx90640To_buffer[i*32 + j] = 180.0 * (mlx90640To_buffer[i*32 + j] - T_min) / (T_max - T_min);}
      getColour(mlx90640To_buffer[i*32 + j]);
      tft.fillRect(280 - j * _SCALE, (240 - _SCALE * 24) + i * _SCALE, _SCALE, _SCALE, tft.color565(R_colour, G_colour, B_colour));  
      // tft.drawBitmap();
      }
   }
   tft.setRotation(SCREEN_ROTATION);
}
#endif


#if defined(DRAW_PIXELS)
// 在一块图像内存上绘制一个同色的方块
void draw_block_bitmap(int x, int y, int w, int max_x, int max_y, uint16_t color, uint16_t* data){
   for(int i =y; i < y + w; i++){
        for(int j = x; j < x + w; j++){
         data[i * max_x + j] = color;
      }
   }
}

// 更新图像内存中的图像
void update_bitmap(bool re_mapcolor=true){
   for(int y=0; y<24; y++){ 
      for(int x=0; x<32; x++){
         int id = (23-y) * 32 + x;
         if (re_mapcolor) {mlx90640To_buffer[id] = 180.0 * (mlx90640To_buffer[id] - T_min) / (T_max - T_min);}
         getColour(mlx90640To_buffer[id]);
         // draw_block_bitmap(x*_SCALE, y*_SCALE, _SCALE, 32*_SCALE, 24*_SCALE, tft.color565(255, 0, 0), heat_bitmap);
         draw_block_bitmap(x*_SCALE, y*_SCALE, _SCALE, 32*_SCALE, 24*_SCALE, tft.color565(R_colour, G_colour, B_colour), heat_bitmap);
      } 
   }
}

void update_bitmap_bio_linear(){
   int value;
   for(int y=0; y<24 * _SCALE; y++){ 
      for(int x=0; x<32 * _SCALE; x++){
         value = bio_linear_interpolation(x, y, mlx90640To_buffer);
         getColour(value);
         heat_bitmap[y * 32 * _SCALE + x] = tft.color565(R_colour, G_colour, B_colour);
      }
   }
}

// 在屏幕上绘制热力图
void draw_heat_image(bool re_mapcolor=true){
   // tft.setRotation(3);
   tft.setRotation(SCREEN_ROTATION);
   if(re_mapcolor){
      update_bitmap_bio_linear();
   }
   tft.pushImage(0, 0, 32*_SCALE, 24*_SCALE, heat_bitmap);
}
#endif


#if defined(DRAW_PIXELS_DMA)
const int lines = 25;
uint16_t  lineBuffer[32 * _SCALE * lines]; // Toggle buffer for lines
uint16_t  dmaBuffer1[32 * _SCALE * lines]; // Toggle buffer for lines
uint16_t  dmaBuffer2[32 * _SCALE * lines]; // Toggle buffer for lines
uint16_t* dmaBufferPtr = dmaBuffer1;
bool dmaBufferSel = 0;
// 在屏幕上绘制热力图
void draw_heat_image(bool = true) {
   tft.setRotation(SCREEN_ROTATION);
   tft.startWrite();
   const bool interpolate = use_upsample;
   const int width = 32 * _SCALE;
   const int height = 24 * _SCALE;
   int usedRows = 0;
   for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
         const int value = interpolate ? bio_linear_interpolation(x, y, mlx90640To_buffer)
            : mlx90640To_buffer[displayedPixelIndex(x, y, _SCALE)];
         getColour(value);
         lineBuffer[x + usedRows * width] = tft.color565(R_colour, G_colour, B_colour);
      }
      ++usedRows;
      if (usedRows == lines || y == height - 1) {
         dmaBufferPtr = dmaBufferSel ? dmaBuffer2 : dmaBuffer1;
         dmaBufferSel = !dmaBufferSel;
         tft.pushImageDMA(0, y + 1 - usedRows, width, usedRows, lineBuffer, dmaBufferPtr);
         usedRows = 0;
      }
   }
   tft.endWrite();
}

#endif

static bool configureSensor() {
   Wire.setClock(400000);
   Wire.setTimeout(35, true);
   if (!isConnected()) return sensorFailure(SensorStage::NoAck);
   uint16_t calibration[832];
   int result = MLX90640_DumpEE(MLX90640_address, calibration);
   if (result != 0) return sensorFailure(SensorStage::ReadCalibration, result);
   result = MLX90640_ExtractParameters(calibration, &mlx90640);
   if (result != 0) return sensorFailure(SensorStage::InvalidCalibration, result);
   result = MLX90640_SetRefreshRate(MLX90640_address, 0x05);
   return result == 0 || sensorFailure(SensorStage::SetRate, result);
}

static bool captureTemperature(ThermalFrame& frame) {
   for (float& value : frame.pixels) value = NAN;
   unsigned subpages = 0;
   for (int attempt = 0; attempt < 4 && subpages != 3; ++attempt) {
      uint16_t sensorFrame[834];
      const int page = MLX90640_GetFrameData(MLX90640_address, sensorFrame);
      if (page < 0 || page > 1) return sensorFailure(SensorStage::ReadFrame, page);
      const float ambient = MLX90640_GetTa(sensorFrame, &mlx90640);
      if (!std::isfinite(ambient)) return sensorFailure(SensorStage::Ambient);
      MLX90640_CalculateTo(sensorFrame, &mlx90640, 0.95f, ambient - TA_SHIFT, frame.pixels);
      subpages |= 1u << page;
   }
   if (subpages != 3) return sensorFailure(SensorStage::Subpages, subpages);

   repairCalibratedBadPixels(frame, mlx90640.brokenPixels);
   repairCalibratedBadPixels(frame, mlx90640.outlierPixels);
   if (!hasValidTemperatures(frame)) return sensorFailure(SensorStage::InvalidPixels);
#if defined(KALMAN)
   for (size_t i = 0; i < ThermalFrame::pixelCount; ++i) {
      frame.pixels[i] = KalmanFilter(&kfpVar3Array[i], frame.pixels[i]);
   }
#endif
   summarizeTemperatures(frame);
   frame.capturedAt = millis();
   sensorStatus.store(static_cast<int>(SensorStage::Ready), std::memory_order_release);
   return true;
}

void task_mlx(void*) {
   pinMode(MLX_VDD, OUTPUT);
   Wire.setSDA(MLX_SDA);
   Wire.setSCL(MLX_SCL);
   bool restartSensor = true;
   unsigned failures = 0;
   static ThermalFrame pending;
   while (power_on) {
      if (restartSensor) {
         Wire.end();
         digitalWrite(MLX_VDD, HIGH);
         vTaskDelay(pdMS_TO_TICKS(50));
         digitalWrite(MLX_VDD, LOW);
         vTaskDelay(pdMS_TO_TICKS(500));
         Wire.begin();
         if (!configureSensor()) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
         }
#if defined(KALMAN)
         KalmanArrayInit();
#endif
         failures = 0;
         restartSensor = false;
      }
      if (!freeze) {
         if (captureTemperature(pending)) {
            mutex_enter_blocking(&temperatureMutex);
            currentTemperature = pending;
            temperaturePublished = true;
            mutex_exit(&temperatureMutex);
            failures = 0;
         } else if (++failures >= 3) {
            restartSensor = true;
         }
      }
      vTaskDelay(pdMS_TO_TICKS(10));
   }
   vTaskDelete(NULL);
}

// 关机
void power_off(){

//    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_OFF);
   for(int i=brightness; i>0; i--){
      analogWrite(SCREEN_BL_PIN, i);
      vTaskDelay(2);
   }
   
   power_on = false;
   digitalWrite(MLX_VDD, HIGH);
   analogWrite(SCREEN_BL_PIN, 0);
   digitalWrite(SCREEN_BL_PIN, LOW);
   vTaskDelay(2000);
   
   xosc_dormant();
//    sleep_run_from_xosc();
   // esp_light_sleep_start();
//    esp_deep_sleep_start();
   vTaskDelete(NULL); 
}

// 背光调节,会限制输入亮度在正确范围内
void set_brightness(int _brightness){
   if (_brightness < 255 && _brightness > 5){
      analogWriteFreq(10000);
      analogWrite(SCREEN_BL_PIN, _brightness);
      brightness = _brightness;
   }else if(_brightness >= 255){analogWrite(SCREEN_BL_PIN, 255); brightness=255;
   }else if(_brightness <= 5)   {analogWrite(SCREEN_BL_PIN, 5); brightness=5;
   }
}

void smooth_on(){
   pinMode(SCREEN_BL_PIN, OUTPUT);
   analogWrite(SCREEN_BL_PIN, 0);
   analogWriteFreq(10000);
   for(int i=0; i<brightness; i++){
      analogWrite(SCREEN_BL_PIN, i);
      vTaskDelay(2);
   }
}

// 平滑的开机
void task_smooth_on(void * ptr){
   smooth_on();
   vTaskDelete(NULL); 
}


uint32_t dt = millis();
void screen_setup(){
   tft.setRotation(SCREEN_ROTATION);
   tft.fillScreen(TFT_BLACK);
   // tft.fillScreen(TFT_GREEN);
   test_points[0][0] = tft.width() / 2;
   test_points[0][1] = (24 * _SCALE) / 2;
   tft.setTextSize(0);
   tft.setCursor(25, 220);
   tft.printf("max: %.2f  ", T_max);
   tft.setCursor(25, 230);
   tft.printf("min: %.2f  ", T_min);

   tft.setCursor(105, 220);
   tft.printf("avg: %.2f  ", T_avg);
   tft.setCursor(105, 230);
   tft.printf("bat: %.2f v ", bat_v);

   tft.setCursor(180, 220);
   tft.printf("bright: %d  ", brightness);
   tft.setCursor(180, 230);
   tft.printf("time: %d ", dt);
   tft.printf("ms     ");
}
void screen_loop(){
   static bool screenHasFrame = false;
   if (!freeze) {
      if (!readTemperature(displayTemperature)) {
         if (screenHasFrame) tft.fillScreen(TFT_BLACK);
         screenHasFrame = false;
         tft.setRotation(SCREEN_ROTATION);
         tft.setTextColor(TFT_WHITE, TFT_BLACK);
         tft.setCursor(15, 110);
         tft.print("Waiting for thermal sensor");
         const auto failure = static_cast<SensorStage>(sensorStatus.load(std::memory_order_acquire));
         tft.setCursor(15, 126);
         tft.printf("%-23s %3d", sensorStageLabel(failure),
            sensorDetail.load(std::memory_order_relaxed));
         vTaskDelay(pdMS_TO_TICKS(20));
         return;
      }
      if (!screenHasFrame) tft.fillScreen(TFT_BLACK);
      screenHasFrame = true;
      T_max = displayTemperature.maximum;
      T_min = displayTemperature.minimum;
      T_avg = displayTemperature.average;
      dt = millis();
      for (size_t i = 0; i < ThermalFrame::pixelCount; ++i) {
         mlx90640To_buffer[i] = plotTemperature(displayTemperature.pixels[i], displayTemperature);
      }
      draw_heat_image();
      dt = millis() - dt;
   } else if (!screenHasFrame) {
      vTaskDelay(pdMS_TO_TICKS(20));
      return;
   }
   if (clear_local_temp) {draw_heat_image(false); clear_local_temp=false;}
   tft.setRotation(SCREEN_ROTATION);
   if (test_points[0][0] != 0 || test_points[0][1] != 0) {
      show_local_temp(test_points[0][0], test_points[0][1]);
   }
   tft.setTextColor(TFT_WHITE, TFT_BLACK); 
   tft.setTextSize(0);
   tft.setCursor(25, 220);
   tft.printf("max: %.2f  ", T_max);
   tft.setCursor(25, 230);
   tft.printf("min: %.2f  ", T_min);

   tft.setCursor(105, 220);
   tft.printf("avg: %.2f  ", T_avg);
   tft.setCursor(105, 230);
   tft.printf("bat: %.2f v ", bat_v);

   tft.setCursor(180, 220);
   tft.printf("bright: %d  ", brightness);
   tft.setCursor(180, 230);
   tft.printf("time: %d ", dt);
   tft.printf("ms     ");
   // vTaskDelay(10);
}

void task_screen_draw(void * ptr){
   screen_setup();
   for(;power_on==true;){
      screen_loop();
   }
   vTaskDelete(NULL);
}

static void sendTemperature() {
   static ThermalFrame frame;
   static uint8_t packet[3092];
   static_assert(sizeof(float) == 4, "USB protocol requires Float32");
   static size_t offset = sizeof(packet);
   static uint32_t sentFrame = 0;
   static bool hasSent = false;
   if (!Serial) {
      offset = sizeof(packet);
      hasSent = false;
      return;
   }
   if (offset == sizeof(packet)) {
      if (!readTemperature(frame) || (hasSent && frame.capturedAt == sentFrame)) return;
      memcpy(packet, "BEGIN", 5);
      const float summary[] = {frame.maximum, frame.minimum, frame.average};
      memcpy(packet + 5, summary, sizeof(summary));
      memcpy(packet + 5 + sizeof(summary), frame.pixels, sizeof(frame.pixels));
      memcpy(packet + sizeof(packet) - 3, "END", 3);
      offset = 0;
      sentFrame = frame.capturedAt;
      hasSent = true;
   }
   const int available = Serial.availableForWrite();
   if (available > 0) {
      const size_t remaining = sizeof(packet) - offset;
      const size_t chunk = remaining < static_cast<size_t>(available)
         ? remaining : static_cast<size_t>(available);
      offset += Serial.write(packet + offset, chunk);
   }
}

void setup1(void)
 {
   Serial.begin(115200);
   EEPROM.begin(128);
   uint8_t value = EEPROM.read(0);
   if (value != 0 && value != 1) {
      value = 0;  
   }
   use_upsample = value;
   brightness = EEPROM.read(1);
   #if defined(SERIAL1_DEBUG)
   Serial1.begin(115200);
   Serial1.println("RP2040 is starting...");
   #endif
   touch.begin();
   // 按钮启用
   pinMode(SCREEN_BL_PIN, OUTPUT);
   digitalWrite(SCREEN_BL_PIN, LOW);
   pinMode(SCREEN_VDD, OUTPUT);
   digitalWrite(SCREEN_VDD, LOW);
   // xTaskCreate(task_mlx, "MLX_FLASHING", 1024 * 4, NULL, 1, NULL);
//  xTaskCreate(task_bat, "BAT_MANAGER", 1024 * 2, NULL, 3, NULL);
   tft.init();
   tft.setSwapBytes(true);
   tft.initDMA();
   screen_setup();
   vTaskDelay(300);
   smooth_on();
}

void loop1() 
{
   screen_loop();
}

void setup(void)
{
   pinMode(buttonPin1, INPUT_PULLUP);
   pinMode(BAT_ADC, INPUT);
   xTaskCreate(task_mlx, "MLX_FLASHING", 1024 * 4, NULL, 1, NULL);
   delay(1000);
   unsigned long btn1_pushed_start_time =  0;
   unsigned long btn2_pushed_start_time =  0;
   bool btn2_pushed = false;
   bool btn2_long_pushed = false;
   bool btn1_pushed = false;
   
   float r1 = 300.;
   float r2 = 680.;
   float coef = (r1+r2) / r2;
   int adc_value = analogRead(BAT_ADC);
   TickType_t xStartTime = xTaskGetTickCount();
   const TickType_t xWait = 5000;

   uint16_t x, y;
   uint16_t start_x, start_y;
   bool long_pushed = false;
   unsigned long touch_pushed_start_time =  0;
   bool touched = false;
   int start_br = brightness;

   
   for(;power_on==true;){
      if (BOOTSEL){  // 长按btn1的关机功能
         if (millis() - btn1_pushed_start_time >= BTN_LONG_PUSH_T){
         power_off();
         Serial1.println("power off");
         } 
         vTaskDelay(5);
         if (BOOTSEL){btn1_pushed=true;}
      }else{
         btn1_pushed_start_time = millis();
         if (btn1_pushed) {  // 短按btn1
         test_points[0][0] = 0;
         test_points[0][1] = 0;
         if (freeze==true){ clear_local_temp=true; }
         }
         btn1_pushed=false;
      }

      if (digitalRead(buttonPin1) == LOW){
         if (millis() - btn2_pushed_start_time >= BTN_LONG_PUSH_T){
            // power_off();
            if (!btn2_long_pushed){
               use_upsample = !use_upsample;
               btn2_long_pushed = true;
               EEPROM.write(0, use_upsample);
               EEPROM.commit();
               }
         }
         vTaskDelay(5);
         if (digitalRead(buttonPin1) == LOW){btn2_pushed=true;}
      }else{
         btn2_pushed_start_time = millis();
         if (btn2_pushed) {
            if (!btn2_long_pushed){freeze = !freeze; }
         }
         btn2_pushed=false;
         btn2_long_pushed = false;
      }

      buttonState1 = BOOTSEL;
      buttonState2 = digitalRead(buttonPin1);
   
      sendTemperature();
      vTaskDelay(pdMS_TO_TICKS(1));

      if(xStartTime + xWait > xTaskGetTickCount()){
      adc_value = analogRead(BAT_ADC);
      bat_v = (float)adc_value / 1024. * 3.3 * coef;
      xStartTime = xTaskGetTickCount();
      }

      if (!touch_updated){touch.update(); touch_updated=true;}
      if (touch_updated) {
      if( touch.tp.touching )
      {
         x= touch.tp.y;
         y = (TFT_WIDTH - 1) - touch.tp.x;
         if (touched==false){start_x = x;  start_y = y; diffy=0; diffx=0;}  // 下降沿
         if (millis() - touch_pushed_start_time >= TOUCH_LONG_PUSH_T){
            long_pushed = true;
            diffx= start_x-x;
            diffy= start_y-y;
            set_brightness(start_br+diffy*5);
            }else{ // 短按的中间
               
            }
      }else{
         touch_pushed_start_time = millis();
         if (touched==true){  // 上升沿
            if (start_br == brightness){
               if (y < 216){test_points[0][0] = x; test_points[0][1] = y;}
            }
            if (long_pushed==false){  // 短按时
               if (y < 216){test_points[0][0] = x; test_points[0][1] = y;}
            }
            start_br = brightness;
            EEPROM.write(1, brightness);
            EEPROM.commit();
            long_pushed = false;  // 上升沿将长按检测标识符进行复位
         }  
      }
      touched = touch.tp.touching;
      touch_updated = false;
   } 
   // mlx_loop();
   vTaskDelay(10);
   }
   vTaskDelete(NULL);
}

void loop() 
{
   vTaskDelay(3000);
}
