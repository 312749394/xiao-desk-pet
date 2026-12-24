#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <utility>

#include "driver/gpio.h"
#include <atomic>
#include "driver/i2s_pdm.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "driver/uart.h"
#include "esp_camera.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "human_face_detect.hpp"
#include "sdkconfig.h"

#include "xiao_pet_config.hpp"

#ifndef CONFIG_PET_BUILD_DIAGNOSTIC
// Set to 0 for NORMAL pet-UI build (draw_pet runs, shows face-tracking pet on LCD).
// Set to 1 for DIAGNOSTIC bring-up build (color bars + face detect, no pet UI).
#define CONFIG_PET_BUILD_DIAGNOSTIC 0
#endif

using namespace xiao_pet;
namespace {
constexpr char TAG[] = "xiao_pet";
constexpr spi_host_device_t LCD_HOST = SPI3_HOST;

enum class PetMode { Idle, Tracking, Sleeping };
enum class LinkState { Disabled, Disconnected, Connected };
struct HardwareState {
  bool lcd = false;
  bool camera = false;
  bool mic = false;
  bool servos = false;
  bool tracking = true;
  bool face_seen = false;
  bool diagnostic = CONFIG_PET_BUILD_DIAGNOSTIC;
  PetMode mode = PetMode::Idle;
  LinkState wifi = LinkState::Disabled;
  LinkState ble = LinkState::Disabled;
  uint32_t camera_frames = 0;
  uint32_t camera_failures = 0;
  uint32_t draw_failures = 0;
  uint32_t last_capture_ms = 0;
  uint32_t last_infer_ms = 0;
  float mic_rms = 0;
  int face_x = 120;
  int face_y = 120;
};
HardwareState state;
uint16_t *pet_buffer = nullptr;
HumanFaceDetect *detector = nullptr;
i2s_chan_handle_t mic_channel = nullptr;
spi_device_handle_t lcd_spi = nullptr;  // SPI device for polling-mode LCD
std::atomic<bool> capture_next_frame{false};
std::atomic<bool> g_score_thr_pending{false};  // thread-safe: console_task sets value, camera_task applies to model
uint64_t last_health_us = 0, last_pet_us = 0, last_mic_us = 0;
std::atomic<uint32_t> manual_face_until_ms{0};
int manual_face_x = 120, manual_face_y = 120;

struct Servo { ledc_channel_t channel; float current, target, min, max; };
Servo pan{LEDC_CHANNEL_0, PAN_CENTER_DEG, PAN_CENTER_DEG, PAN_MIN_DEG, PAN_MAX_DEG};
Servo tilt{LEDC_CHANNEL_1, TILT_CENTER_DEG, TILT_CENTER_DEG, TILT_MIN_DEG, TILT_MAX_DEG};
// Runtime-tunable tracking params so the user can adjust the "feel" from serial
// (commands: gain / pgain / tgain / sign / psign / tsign).
float g_pan_gain = TRACK_PAN_GAIN;
int g_face_lost_frames = FACE_LOST_FRAMES;  // live-tunable face-present hysteresis; `flost N` to change
float g_score_thr = FACE_SCORE_THR;        // live-tunable detection score threshold; `sthr N` to change
bool g_preview = false;  // headless ASCII preview OFF by default (send 'preview on' to view); OFF cuts the 2s USB burst load that perturbed servo power
float g_tilt_gain = TRACK_TILT_GAIN;
int g_pan_sign = TRACK_PAN_SIGN;
int g_tilt_sign = TRACK_TILT_SIGN;

uint16_t color(uint8_t r, uint8_t g, uint8_t b) { return ((r & 0xf8) << 8) | ((g & 0xfc) << 3) | (b >> 3); }
float clamp(float v, float lo, float hi) { return std::max(lo, std::min(hi, v)); }
const char *link_name(LinkState s) { return s == LinkState::Connected ? "connected" : s == LinkState::Disconnected ? "disconnected" : "disabled"; }

void log_error(const char *name, esp_err_t err) { ESP_LOGW(TAG, "%s unavailable: %s (0x%x); continuing", name, esp_err_to_name(err), err); }
void servo_write(const Servo &s) {
  int us = SERVO_MIN_US + static_cast<int>((clamp(s.current, s.min, s.max) / 180.f) * (SERVO_MAX_US - SERVO_MIN_US));
  uint32_t duty = static_cast<uint32_t>((static_cast<uint64_t>(us) * 16383U) / 20000U);
  ledc_set_duty(LEDC_LOW_SPEED_MODE, s.channel, duty);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, s.channel);
}
void update_servos() {
  if (!state.servos || state.mode == PetMode::Sleeping) return;
  for (Servo *s : {&pan, &tilt}) {
    float d = s->target - s->current;
    if (std::fabs(d) >= 0.5f) { s->current = clamp(s->current + d * 0.6f, s->min, s->max); servo_write(*s); }  // 60%/frame smoothing; 0.5deg deadband kills residual micro-jitter from detector noise
  }
}
void do_center() {
  pan.target = pan.current = PAN_CENTER_DEG;
  tilt.target = tilt.current = TILT_CENTER_DEG;
  servo_write(pan); servo_write(tilt);   // immediate physical return to center (don't wait for update loop)
  state.tracking = false;                // hold center; otherwise camera_task rewrites target every frame from the face position
  ESP_LOGI(TAG, "Center: returned to %d deg, tracking paused (send 'track on' to resume)", (int)PAN_CENTER_DEG);
}
bool init_servos() {
  ledc_timer_config_t timer = {.speed_mode=LEDC_LOW_SPEED_MODE,.duty_resolution=LEDC_TIMER_14_BIT,.timer_num=LEDC_TIMER_0,.freq_hz=SERVO_FREQ_HZ,.clk_cfg=LEDC_USE_RTC8M_CLK};  // RTC8M(8MHz) independent of APB/DFS: no PWM glitch when CPU freq scales (kills periodic servo micro-jitter)
  if (ledc_timer_config(&timer) != ESP_OK) return false;
  for (const auto &[gpio, channel] : {std::pair{PAN_GPIO, LEDC_CHANNEL_0}, std::pair{TILT_GPIO, LEDC_CHANNEL_1}}) {
    ledc_channel_config_t cfg = {}; cfg.gpio_num=gpio; cfg.speed_mode=LEDC_LOW_SPEED_MODE; cfg.channel=channel; cfg.intr_type=LEDC_INTR_DISABLE; cfg.timer_sel=LEDC_TIMER_0;
    if (ledc_channel_config(&cfg) != ESP_OK) return false;
  }
  state.servos = true; servo_write(pan); servo_write(tilt); ESP_LOGI(TAG, "Servo: ready pan=%d tilt=%d", PAN_GPIO, TILT_GPIO); return true;
}

// ---- ST7789 SPI helpers (robust) ----
// CS is driven MANUALLY (spics_io_num=-1) and held LOW across the ENTIRE
// command+parameter frame. Releasing CS between the command byte and its
// parameters breaks many ST7789 clones (the panel re-latches the param byte
// as a new command), so we never split them.
inline void lcd_cs_assert()  { gpio_set_level(static_cast<gpio_num_t>(LCD_CS_GPIO), 0); }
inline void lcd_cs_release() { gpio_set_level(static_cast<gpio_num_t>(LCD_CS_GPIO), 1); }

static void lcd_tx_bytes(const uint8_t *data, int n) {
  if (n <= 0) return;
  // ESP32-S3 SPI DMA hard limit is 32768 bytes per transaction
  // (SPI_LL_DMA_MAX_BIT_LEN = 1<<18 bits, see esp32s3 hal/spi_ll.h). A full
  // framebuffer (240*240*2 = 115200 bytes) must be split. CS is held low by the
  // caller across ALL chunks, so the ST7789 sees one continuous write.
  const int CHUNK = 32768;
  while (n > 0) {
    int c = n > CHUNK ? CHUNK : n;
    spi_transaction_t t = {};
    t.length = (size_t)c * 8u;
    t.tx_buffer = data;
    esp_err_t r = spi_device_transmit(lcd_spi, &t);
    if (r != ESP_OK) {
      state.draw_failures++;
      if (state.draw_failures < 8) ESP_LOGW(TAG, "LCD spi tx(%d) err %s", c, esp_err_to_name(r));
      return;
    }
    data += c; n -= c;
  }
}

// One command byte + optional parameters, CS held low for the whole access.
static void lcd_cmd(uint8_t c, const uint8_t *params = nullptr, int n = 0) {
  lcd_cs_assert();
  gpio_set_level(static_cast<gpio_num_t>(LCD_DC_GPIO), 0); // DC = command
  lcd_tx_bytes(&c, 1);
  if (n > 0 && params) {
    gpio_set_level(static_cast<gpio_num_t>(LCD_DC_GPIO), 1); // DC = data
    lcd_tx_bytes(params, n);
  }
  lcd_cs_release();
}

// Raw data write (caller already put panel in RAMWR mode), CS held low across block.
static void lcd_data_only(const uint8_t *data, int n) {
  lcd_cs_assert();
  gpio_set_level(static_cast<gpio_num_t>(LCD_DC_GPIO), 1); // DC = data
  lcd_tx_bytes(data, n);
  lcd_cs_release();
}

// Kept for the (disabled) camera-preview path.
void lcd_spi_color_chunked(const uint8_t *d, int total) { lcd_data_only(d, total); }

void lcd_set_window(int x1, int y1, int x2, int y2) {
  uint8_t ca[4] = {(uint8_t)(x1>>8),(uint8_t)x1,(uint8_t)(x2>>8),(uint8_t)x2};
  uint8_t ra[4] = {(uint8_t)(y1>>8),(uint8_t)y1,(uint8_t)(y2>>8),(uint8_t)y2};
  lcd_cmd(0x2A, ca, 4);
  lcd_cmd(0x2B, ra, 4);
  lcd_cmd(0x2C); // RAMWR
}
void lcd_draw() {
  if (state.lcd && pet_buffer) {
    // CRITICAL: CASET + RASET + RAMWR + pixel data must all stay within a
    // single CS-low access. Releasing CS after RAMWR makes several ST7789
    // clones drop the data stream (they expect continuous clocking until CS
    // rises again). Keep it one transaction.
    lcd_cs_assert();
    uint8_t b;
    // CASET (0x2A) x1..x2
    gpio_set_level(static_cast<gpio_num_t>(LCD_DC_GPIO), 0);
    b = 0x2A; lcd_tx_bytes(&b, 1);
    gpio_set_level(static_cast<gpio_num_t>(LCD_DC_GPIO), 1);
    uint8_t ca[4] = {0, 0, (uint8_t)((LCD_WIDTH-1)>>8), (uint8_t)(LCD_WIDTH-1)};
    lcd_tx_bytes(ca, 4);
    // RASET (0x2B) y1..y2
    gpio_set_level(static_cast<gpio_num_t>(LCD_DC_GPIO), 0);
    b = 0x2B; lcd_tx_bytes(&b, 1);
    gpio_set_level(static_cast<gpio_num_t>(LCD_DC_GPIO), 1);
    uint8_t ra[4] = {0, 0, (uint8_t)((LCD_HEIGHT-1)>>8), (uint8_t)(LCD_HEIGHT-1)};
    lcd_tx_bytes(ra, 4);
    // RAMWR (0x2C) + continuous pixel data
    gpio_set_level(static_cast<gpio_num_t>(LCD_DC_GPIO), 0);
    b = 0x2C; lcd_tx_bytes(&b, 1);
    gpio_set_level(static_cast<gpio_num_t>(LCD_DC_GPIO), 1);
    lcd_tx_bytes((const uint8_t*)pet_buffer, LCD_WIDTH*LCD_HEIGHT*2);
    lcd_cs_release();
  }
}
void lcd_fill(uint16_t c) { if (!pet_buffer) return; std::fill(pet_buffer, pet_buffer+LCD_WIDTH*LCD_HEIGHT,c); }
void rect(int x,int y,int w,int h,uint16_t c) { if(!pet_buffer)return; for(int yy=std::max(0,y);yy<std::min(LCD_HEIGHT,y+h);++yy) for(int xx=std::max(0,x);xx<std::min(LCD_WIDTH,x+w);++xx) pet_buffer[yy*LCD_WIDTH+xx]=c; }
void circle(int cx,int cy,int r,uint16_t c) { if(!pet_buffer)return; for(int y=-r;y<=r;y++) for(int x=-r;x<=r;x++) if(x*x+y*y<=r*r && cx+x>=0&&cx+x<LCD_WIDTH&&cy+y>=0&&cy+y<LCD_HEIGHT) pet_buffer[(cy+y)*LCD_WIDTH+cx+x]=c; }
void draw_wifi(int x,int y,LinkState s){ uint16_t c=s==LinkState::Connected?color(80,220,255):color(75,75,75); circle(x,y+12,3,c); rect(x-13,y+7,26,2,c); rect(x-9,y+3,18,2,c); rect(x-5,y-1,10,2,c); }
void draw_ble(int x,int y,LinkState s){ uint16_t c=s==LinkState::Connected?color(100,150,255):color(75,75,75); rect(x,y,2,25,c); rect(x+2,y+3,2,2,c); rect(x+4,y+5,2,2,c); rect(x+6,y+7,2,2,c); rect(x+4,y+18,2,2,c); rect(x+2,y+20,2,2,c); }
void draw_pet() {
  if (!state.lcd || !pet_buffer) return;
  uint16_t bg = state.mode==PetMode::Sleeping ? color(8,18,56) : state.face_seen ? color(8,48,38) : color(14,16,25);
  lcd_fill(bg); draw_wifi(196,12,state.wifi); draw_ble(218,10,state.ble);
  int ox=0,oy=0,px=0,py=0;  // 眼白偏移(ox,oy) + 瞳孔在眼白内额外偏移(px,py)
  if(state.mode==PetMode::Tracking&&state.face_seen){
    // 眼睛跟随：人脸中心相对画面正中(120,120)的归一化相对距离[-1,1]
    float rx=(state.face_x-120)/120.0f; if(rx>1)rx=1; if(rx<-1)rx=-1;
    float ry=(state.face_y-120)/120.0f; if(ry>1)ry=1; if(ry<-1)ry=-1;
    ox=(int)(rx*22.0f); oy=(int)(ry*18.0f);        // 眼白整体跟随，最大 ±22/±18px
    px=ox+(int)(rx*14.0f); py=oy+(int)(ry*11.0f);  // 瞳孔同向再转(眼白半径27-瞳孔10=17 余量内)
  }
  uint16_t eye=state.face_seen?color(125,255,180):color(235,245,255);
  if(state.mode==PetMode::Sleeping){rect(48,93,48,5,eye);rect(144,93,48,5,eye);rect(98,150,44,4,eye);}else{circle(72+ox,92+oy,27,eye);circle(168+ox,92+oy,27,eye);circle(72+px,92+py,10,color(0,0,0));circle(168+px,92+py,10,color(0,0,0));rect(96,151,48,5,eye);}
  lcd_draw();
}
bool init_lcd() {
  // Detach UART0 from GPIO43/44 so its TX/RX drivers cannot fight the SPI CS/BL lines.
  // NOTE: GPIO43/44 are UART0 (D6/D7), NOT USB-Serial/JTAG. The ESP32-S3 USB-Serial/JTAG
  // lives on GPIO19/20 (USB D-/D+) and does NOT interfere with 43/44. uart_set_pin(-1)
  // is sufficient to release 43/44 for LCD CS/BL; USB console should remain ON for logging.
  uart_set_pin(UART_NUM_0, -1, -1, -1, -1);
  // Control pins: BL, DC, CS, RST as GPIO outputs.
  gpio_set_direction(static_cast<gpio_num_t>(LCD_BL_GPIO), GPIO_MODE_OUTPUT); gpio_set_level(static_cast<gpio_num_t>(LCD_BL_GPIO), 1);
  gpio_set_direction(static_cast<gpio_num_t>(LCD_DC_GPIO),   GPIO_MODE_OUTPUT); gpio_set_level(static_cast<gpio_num_t>(LCD_DC_GPIO), 1);
  gpio_set_direction(static_cast<gpio_num_t>(LCD_CS_GPIO),   GPIO_MODE_OUTPUT); lcd_cs_release(); // CS idle high
  // RST is optional: PCB pulls LCD RES to 3V3 (no MCU pin). Only drive it if wired.
  if (LCD_RST_GPIO >= 0) {
    gpio_set_direction(static_cast<gpio_num_t>(LCD_RST_GPIO), GPIO_MODE_OUTPUT);
    gpio_set_level(static_cast<gpio_num_t>(LCD_RST_GPIO), 1);
    gpio_set_level(static_cast<gpio_num_t>(LCD_RST_GPIO), 0); vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(static_cast<gpio_num_t>(LCD_RST_GPIO), 1); vTaskDelay(pdMS_TO_TICKS(120));
  }
  // SPI bus. DMA_AUTO lets the driver chain descriptors so a FULL framebuffer
  // (240*240*2 = 115200 bytes) goes out in ONE transaction. max_transfer_sz MUST
  // be >= the largest single transfer we issue, otherwise spi_master's
  // check_trans_valid() rejects it with "txdata transfer > host maximum" and the
  // pixels never leave the MCU (== black screen). 4096 here was the bug.
  spi_bus_config_t bus={.mosi_io_num=LCD_MOSI_GPIO,.miso_io_num=GPIO_NUM_NC,.sclk_io_num=LCD_SCK_GPIO,.quadwp_io_num=GPIO_NUM_NC,.quadhd_io_num=GPIO_NUM_NC,.max_transfer_sz=LCD_WIDTH*LCD_HEIGHT*2};
  esp_err_t e=spi_bus_initialize(LCD_HOST,&bus,SPI_DMA_CH_AUTO); if(e!=ESP_OK){log_error("LCD SPI",e);return false;}
  spi_device_interface_config_t devcfg={
    .command_bits=0,.address_bits=0,.dummy_bits=0,.mode=0,
    .duty_cycle_pos=128,.cs_ena_pretrans=0,.cs_ena_posttrans=0,
    .clock_speed_hz=LCD_SPI_CLOCK_HZ,.input_delay_ns=0,
    .spics_io_num=-1,.flags=0,
    .queue_size=1,.pre_cb=nullptr,.post_cb=nullptr
  };
  e=spi_bus_add_device(LCD_HOST,&devcfg,&lcd_spi); if(e!=ESP_OK){log_error("LCD SPI dev",e);return false;}
  ESP_LOGI(TAG,"LCD: SPI bus+device OK (host=%d clk=%d DMA_AUTO)",(int)LCD_HOST,LCD_SPI_CLOCK_HZ);

  // ---- Canonical ST7789 240x240 init (CS wrapped per command+params) ----
  lcd_cmd(0x01); vTaskDelay(pdMS_TO_TICKS(150));                     // SWRESET (HW RST pin not driven; use software reset per datasheet)
  lcd_cmd(0x11); vTaskDelay(pdMS_TO_TICKS(120));                     // SLPOUT
  lcd_cmd(0x3A, (uint8_t[]){0x55}, 1);                             // COLMOD 16bpp RGB565
  uint8_t madctl = LCD_BGR_ORDER ? (uint8_t)0x08 : (uint8_t)0x00;    // 0x08=BGR, else RGB
  lcd_cmd(0x36, &madctl, 1);                                        // MADCTL orientation/order
  lcd_cmd(0xB2, (uint8_t[]){0x0C,0x0C,0x00,0x33,0x33}, 5);      // PORCTRL
  lcd_cmd(0xB7, (uint8_t[]){0x35}, 1);                             // GCTRL
  lcd_cmd(0xBB, (uint8_t[]){0x19}, 1);                             // VCOMS
  lcd_cmd(0xC0, (uint8_t[]){0x2C}, 1);                             // LCMCTRL
  lcd_cmd(0xC2, (uint8_t[]){0x01}, 1);                             // VDVVRHEN
  lcd_cmd(0xC3, (uint8_t[]){0x12}, 1);                             // VRHS
  lcd_cmd(0xC4, (uint8_t[]){0x20}, 1);                             // VDVS
  lcd_cmd(0xC6, (uint8_t[]){0x0F}, 1);                             // FRCTRL2
  lcd_cmd(0xD0, (uint8_t[]){0xA4,0xA1}, 2);                       // PWCTRL1
  lcd_cmd(0xE0, (uint8_t[]){0xD0,0x04,0x0D,0x11,0x13,0x2B,0x3F,0x54,0x4C,0x18,0x0D,0x0B,0x1F,0x23}, 14); // PVGAM
  lcd_cmd(0xE1, (uint8_t[]){0xD0,0x04,0x0C,0x11,0x13,0x2C,0x3F,0x44,0x51,0x2F,0x1F,0x1F,0x20,0x23}, 14); // NVGAM
  if (LCD_INVERT_COLOR) lcd_cmd(0x21);                               // INVON
  lcd_cmd(0x13); vTaskDelay(pdMS_TO_TICKS(10));                     // NORON
  lcd_cmd(0x2A, (uint8_t[]){0x00,0x00,0x00,0xEF}, 4);           // CASET full 240 (square 240x240 panel, no VSHS offset)
  lcd_cmd(0x2B, (uint8_t[]){0x00,0x00,0x00,0xEF}, 4);           // RASET full 240
  lcd_cmd(0x29); vTaskDelay(pdMS_TO_TICKS(20));                     // DISPON
  ESP_LOGI(TAG,"LCD: ST7789 full init done (CS-wrapped, clk=%d)", LCD_SPI_CLOCK_HZ);

  // Framebuffer in PSRAM (driver bounce-copy handles cache coherency for DMA).
  pet_buffer=static_cast<uint16_t*>(heap_caps_malloc(LCD_WIDTH*LCD_HEIGHT*2,MALLOC_CAP_SPIRAM));
  if(!pet_buffer) pet_buffer=static_cast<uint16_t*>(heap_caps_malloc(LCD_WIDTH*LCD_HEIGHT*2,MALLOC_CAP_DMA));
  if(!pet_buffer){ESP_LOGW(TAG,"LCD framebuffer unavailable");return false;}
  state.lcd=true;

  // ---- SELF-VERIFYING BOOT SWEEP (runs on every reset) ----
  // You should SEE: red -> green -> blue -> white (~1s each).
  // If you see these colors, data reaches GRAM (wiring+init OK).
  // If still BLACK, the fault is at the signal/pin level -> recheck the photo mapping.
  const uint16_t sweep[4] = { color(255,0,0), color(0,255,0), color(0,0,255), color(255,255,255) };
  const char *names[4] = { "RED", "GREEN", "BLUE", "WHITE" };
  for (int i = 0; i < 4; i++) {
    lcd_fill(sweep[i]); lcd_draw();
    ESP_LOGI(TAG,"LCD: boot sweep %d = %s", i, names[i]);
    vTaskDelay(pdMS_TO_TICKS(800));
  }
  ESP_LOGI(TAG,"LCD: ready, BL=HIGH, SPI=%d", LCD_SPI_CLOCK_HZ);
  return true;
}
void diagnostic_colors(){ if(!state.lcd)return; for(uint16_t c:{color(255,0,0),color(0,255,0),color(0,0,255),color(255,255,255)}){lcd_fill(c);lcd_draw();vTaskDelay(pdMS_TO_TICKS(350));} }

bool init_camera(){ if(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)==0){ESP_LOGW(TAG,"Camera unavailable: PSRAM not found; continuing");return false;} camera_config_t c={}; c.ledc_channel=LEDC_CHANNEL_2;c.ledc_timer=LEDC_TIMER_1;c.pin_d0=CAM_Y2;c.pin_d1=CAM_Y3;c.pin_d2=CAM_Y4;c.pin_d3=CAM_Y5;c.pin_d4=CAM_Y6;c.pin_d5=CAM_Y7;c.pin_d6=CAM_Y8;c.pin_d7=CAM_Y9;c.pin_xclk=CAM_XCLK;c.pin_pclk=CAM_PCLK;c.pin_vsync=CAM_VSYNC;c.pin_href=CAM_HREF;c.pin_sccb_sda=CAM_SIOD;c.pin_sccb_scl=CAM_SIOC;c.pin_pwdn=-1;c.pin_reset=-1;c.xclk_freq_hz=20000000;c.pixel_format=PIXFORMAT_RGB565;c.frame_size=FRAMESIZE_240X240;c.jpeg_quality=12;c.fb_count=2;c.grab_mode=CAMERA_GRAB_LATEST;c.fb_location=CAMERA_FB_IN_PSRAM; esp_err_t e=esp_camera_init(&c);if(e!=ESP_OK){log_error("Camera",e);return false;}state.camera=true;detector=new HumanFaceDetect();detector->set_score_thr(g_score_thr,0);detector->set_score_thr(g_score_thr,1);detector->set_nms_thr(0.7f,0);detector->set_nms_thr(0.7f,1);ESP_LOGI(TAG,"Camera: ready RGB565BE 240x240; face model ready (score=%.2f nms=0.7)",g_score_thr);return true;}
bool init_mic(){ i2s_chan_config_t cc=I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0,I2S_ROLE_MASTER);cc.dma_desc_num=6;cc.dma_frame_num=128; if(i2s_new_channel(&cc,nullptr,&mic_channel)!=ESP_OK)return false; i2s_pdm_rx_config_t cfg={.clk_cfg=I2S_PDM_RX_CLK_DEFAULT_CONFIG(MIC_SAMPLE_RATE),.slot_cfg=I2S_PDM_RX_SLOT_PCM_FMT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,I2S_SLOT_MODE_MONO),.gpio_cfg={.clk=static_cast<gpio_num_t>(MIC_CLK_GPIO),.din=static_cast<gpio_num_t>(MIC_DATA_GPIO),.invert_flags={.clk_inv=false,}}};esp_err_t e=i2s_channel_init_pdm_rx_mode(mic_channel,&cfg);if(e!=ESP_OK||i2s_channel_enable(mic_channel)!=ESP_OK){log_error("Microphone",e);return false;}state.mic=true;ESP_LOGI(TAG,"Mic: PDM ready 16kHz CLK=%d DATA=%d",MIC_CLK_GPIO,MIC_DATA_GPIO);return true;}
void update_mic(){if(!state.mic)return;int16_t buf[128];size_t n=0;if(i2s_channel_read(mic_channel,buf,sizeof(buf),&n,0)!=ESP_OK||n<2)return;uint64_t sum=0;for(size_t i=0;i<n/2;i++)sum+=static_cast<int32_t>(buf[i])*buf[i];state.mic_rms=std::sqrt(static_cast<float>(sum/(n/2)));}

void health(){uint64_t n=esp_timer_get_time();if(n-last_health_us<HEALTH_LOG_INTERVAL_MS*1000ULL)return;last_health_us=n;ESP_LOGI(TAG,"Health: mode=%d face=%d lcd=%d cam=%d mic=%d servo=%d heap=%uKB psram=%uKB frames=%lu fail=%lu cap=%lums infer=%lums rms=%.0f pan=%.1f tilt=%.1f fx=%d fy=%d",static_cast<int>(state.mode),state.face_seen?1:0,state.lcd,state.camera,state.mic,state.servos,esp_get_free_heap_size()/1024,heap_caps_get_free_size(MALLOC_CAP_SPIRAM)/1024,(unsigned long)state.camera_frames,(unsigned long)state.camera_failures,(unsigned long)state.last_capture_ms,(unsigned long)state.last_infer_ms,state.mic_rms,pan.current,tilt.current,state.face_x,state.face_y);}
// Headless ASCII preview: downsample the 240x240 RGB565BE frame to a 60x30
// luminance grid so the camera view + face position are visible on ANY serial
// monitor (no LCD needed). Face-center cell is marked 'O'.
static const char* kAsciiRamp = " .:-=+*#%@";
void print_ascii_preview(const uint8_t* buf, int w, int h) {
  constexpr int GW = 60, GH = 30;
  int fx_cell = -1, fy_cell = -1;
  if (state.face_seen) { fx_cell = (state.face_x * GW) / w; fy_cell = (state.face_y * GH) / h; }
  printf("==== CAM %dx%d  FACE=%d fx=%d fy=%d | pan tgt=%.1f now=%.1f | tilt tgt=%.1f now=%.1f | gain=%.2f/%.2f sign=%d/%d ====\n",
         w, h, state.face_seen ? 1 : 0, state.face_x, state.face_y,
         pan.target, pan.current, tilt.target, tilt.current, g_pan_gain, g_tilt_gain, g_pan_sign, g_tilt_sign);
  char line[GW + 2];
  for (int gy = 0; gy < GH; gy++) {
    for (int gx = 0; gx < GW; gx++) {
      int px = (gx * w) / GW, py = (gy * h) / GH;
      const uint8_t* p = buf + (py * w + px) * 2;
      uint16_t v = (uint16_t(p[0]) << 8) | p[1];  // RGB565BE
      int r = (v >> 11) & 0x1F, g = (v >> 5) & 0x3F, b = v & 0x1F;
      int lum = (77 * r + 150 * g + 29 * b) >> 8;  // ~0..49
      int idx = lum / 5; if (idx > 9) idx = 9;
      line[gx] = (gx == fx_cell && gy == fy_cell) ? 'O' : kAsciiRamp[idx];
    }
    line[GW] = '\n'; line[GW + 1] = '\0';
    fputs(line, stdout);
  }
  fflush(stdout);
}

void camera_task(void*){static int s_face_miss=0;while(true){if(g_score_thr_pending.exchange(false)){detector->set_score_thr(g_score_thr,0);detector->set_score_thr(g_score_thr,1);ESP_LOGI(TAG,"Score thr updated to %.2f",g_score_thr);}if(!state.camera){vTaskDelay(pdMS_TO_TICKS(1000));continue;}uint64_t t=esp_timer_get_time();camera_fb_t*f=esp_camera_fb_get();state.last_capture_ms=(esp_timer_get_time()-t)/1000;if(!f){state.camera_failures++;vTaskDelay(pdMS_TO_TICKS(100));continue;}t=esp_timer_get_time();dl::image::img_t img={.data=f->buf,.width=static_cast<uint16_t>(f->width),.height=static_cast<uint16_t>(f->height),.pix_type=dl::image::DL_IMAGE_PIX_TYPE_RGB565BE};auto&r=detector->run(img);state.last_infer_ms=(esp_timer_get_time()-t)/1000;int best=0;int ndet=r.size();float best_score=0.0f;for(const auto&x:r){int a=(x.box[2]-x.box[0])*(x.box[3]-x.box[1]);if(a>best){best=a;best_score=x.score;state.face_x=(x.box[0]+x.box[2])/2;state.face_y=(x.box[1]+x.box[3])/2;}}uint32_t now_ms=(uint32_t)(esp_timer_get_time()/1000);if(manual_face_until_ms.load()>now_ms){state.face_seen=true;state.face_x=manual_face_x;state.face_y=manual_face_y;s_face_miss=0;}
else if(best>0){state.face_seen=true;s_face_miss=0;}              // frame has a face -> present (ACQUIRED stays)
else{ s_face_miss++; if(s_face_miss>=g_face_lost_frames) state.face_seen=false; }  // only LOSE after N consecutive misses (hysteresis)
if(state.face_seen&&state.tracking&&state.mode!=PetMode::Sleeping){state.mode=PetMode::Tracking;
    static float fx_s=120.0f, fy_s=120.0f;  // low-pass the detected center to remove jitter (servo-shake fix)
    fx_s += ((float)state.face_x - fx_s) * TRACK_LPF_ALPHA;
    fy_s += ((float)state.face_y - fy_s) * TRACK_LPF_ALPHA;
    int ex=(int)(fx_s+0.5f)-120, ey=(int)(fy_s+0.5f)-120;
    if(abs(ex)>TRACK_DEAD_BAND_PX)pan.target=clamp(PAN_CENTER_DEG+(float)ex*g_pan_gain*g_pan_sign,pan.min,pan.max);
    if(abs(ey)>TRACK_DEAD_BAND_PX)tilt.target=clamp(TILT_CENTER_DEG+(float)ey*g_tilt_gain*g_tilt_sign,tilt.min,tilt.max);}else if(state.mode==PetMode::Tracking)state.mode=PetMode::Idle;static bool prev_face=false;if(state.face_seen&&!prev_face)ESP_LOGI(TAG,"FACE ACQUIRED ndet=%d fx=%d fy=%d score=%.2f (pan_tgt=%.1f tilt_tgt=%.1f)",ndet,state.face_x,state.face_y,best_score,pan.target,tilt.target);else if(!state.face_seen&&prev_face)ESP_LOGI(TAG,"FACE LOST (pan=%.1f tilt=%.1f)",pan.current,tilt.current);prev_face=state.face_seen;{static uint64_t last_ascii_us=0;if(!PET_ENABLE_LCD&&g_preview&&esp_timer_get_time()-last_ascii_us>=5000000ULL){last_ascii_us=esp_timer_get_time();print_ascii_preview(f->buf,f->width,f->height);}}
if(ndet>0){/* per-face detail removed; edge-triggered FACE ACQUIRED/LOST logged above */}
if(capture_next_frame){capture_next_frame=false;printf("FRAME_HEX %d %d %d\n",f->width,f->height,f->format);for(int i=0;i<f->len;i+=32){int n=f->len-i;if(n>32)n=32;for(int j=0;j<n;j++)printf("%02X",f->buf[i+j]);printf("\n");}printf("FRAME_END\n");fflush(stdout);}
if(state.diagnostic&&state.lcd&&false){lcd_set_window(0,0,f->width-1,f->height-1);lcd_spi_color_chunked((uint8_t*)f->buf,f->len);}
esp_camera_fb_return(f);state.camera_frames++;vTaskDelay(pdMS_TO_TICKS(10));}}
void button_task(void*){bool last=true,stable=true;uint64_t changed=0,down=0;gpio_set_pull_mode(static_cast<gpio_num_t>(MODE_BUTTON_GPIO),GPIO_PULLUP_ONLY);gpio_set_direction(static_cast<gpio_num_t>(MODE_BUTTON_GPIO),GPIO_MODE_INPUT);while(true){bool raw=gpio_get_level(static_cast<gpio_num_t>(MODE_BUTTON_GPIO));uint64_t now=esp_timer_get_time()/1000;if(raw!=last){last=raw;changed=now;}if(now-changed>BUTTON_DEBOUNCE_MS&&raw!=stable){stable=raw;if(!stable)down=now;else{uint64_t held=now-down;if(held>BUTTON_LONG_MAX_MS){state.mode=state.mode==PetMode::Sleeping?PetMode::Idle:PetMode::Sleeping;ESP_LOGI(TAG,"Button: sleep toggle");}else if(held>BUTTON_SHORT_MAX_MS){state.tracking=!state.tracking;ESP_LOGI(TAG,"Button: tracking=%d",state.tracking);}else{do_center();}}}vTaskDelay(pdMS_TO_TICKS(15));}}
void serial_help(){printf("commands: status, center, sleep, wake, track on/off, pan N, tilt N, face x y w h, gain N, pgain N, tgain N, sign, psign, tsign, flost N, sthr N, mic, camera, capture, preview on/off, help\n");}
void console_task(void*){char l[64];serial_help();while(true){if(!fgets(l,sizeof(l),stdin)){vTaskDelay(pdMS_TO_TICKS(100));continue;}int v,x,y,w,h;float vf;if(!strncmp(l,"status",6)){last_health_us=0;health();}else if(!strncmp(l,"center",6)){do_center();}else if(!strncmp(l,"sleep",5))state.mode=PetMode::Sleeping;else if(!strncmp(l,"wake",4))state.mode=PetMode::Idle;else if(!strncmp(l,"track on",8))state.tracking=true;else if(!strncmp(l,"track off",9))state.tracking=false;else if(sscanf(l,"pan %d",&v)==1)pan.target=clamp(v,pan.min,pan.max);else if(sscanf(l,"tilt %d",&v)==1)tilt.target=clamp(v,tilt.min,tilt.max);else if(sscanf(l,"gain %f",&vf)>=1){g_pan_gain=clamp(vf,0.0f,2.0f);g_tilt_gain=g_pan_gain;printf("gain=%.2f (both)\n",g_pan_gain);}else if(sscanf(l,"pgain %f",&vf)>=1){g_pan_gain=clamp(vf,0.0f,2.0f);printf("pan gain=%.2f\n",g_pan_gain);}else if(sscanf(l,"tgain %f",&vf)>=1){g_tilt_gain=clamp(vf,0.0f,2.0f);printf("tilt gain=%.2f\n",g_tilt_gain);}else if(!strncmp(l,"sign",4)){g_pan_sign=-g_pan_sign;g_tilt_sign=-g_tilt_sign;printf("sign=%d/%d\n",g_pan_sign,g_tilt_sign);}else if(!strncmp(l,"psign",5)){g_pan_sign=-g_pan_sign;printf("pan sign=%d\n",g_pan_sign);}else if(!strncmp(l,"tsign",5)){g_tilt_sign=-g_tilt_sign;printf("tilt sign=%d\n",g_tilt_sign);}else if(sscanf(l,"face %d %d %d %d",&x,&y,&w,&h)==4){manual_face_x=x+w/2;manual_face_y=y+h/2;manual_face_until_ms.store((uint32_t)(esp_timer_get_time()/1000)+MANUAL_FACE_DURATION_MS);printf("manual face injected (%d ms)\n",MANUAL_FACE_DURATION_MS);}else if(!strncmp(l,"mic",3))printf("mic ready=%d rms=%.0f\n",state.mic,state.mic_rms);else if(!strncmp(l,"camera",6))printf("camera ready=%d frames=%lu capture=%lums infer=%lums\n",state.camera,(unsigned long)state.camera_frames,(unsigned long)state.last_capture_ms,(unsigned long)state.last_infer_ms);else if(!strncmp(l,"help",4))serial_help();else if(!strncmp(l,"capture",7)){capture_next_frame=true;printf("capture queued\n");}
else if(sscanf(l,"flost %d",&v)==1){g_face_lost_frames=clamp(v,1,40);printf("face-lost-frames=%d\n",g_face_lost_frames);}else if(sscanf(l,"sthr %f",&vf)==1){g_score_thr=clamp(vf,0.05f,1.0f);g_score_thr_pending.store(true);printf("score-thr=%.2f (pending — applied next camera frame)\n",g_score_thr);}else if(!strncmp(l,"preview on",10)){g_preview=true;printf("preview on\n");}else if(!strncmp(l,"preview off",11)){g_preview=false;printf("preview off (USB burst off)\n");}}}
void pet_task(void*){while(true){uint64_t n=esp_timer_get_time();if(state.mic&&n-last_mic_us>MIC_SAMPLE_INTERVAL_MS*1000ULL){last_mic_us=n;update_mic();}if(PET_ENABLE_LCD&&!state.diagnostic&&n-last_pet_us>PET_DRAW_INTERVAL_MS*1000ULL){last_pet_us=n;draw_pet();}update_servos();{static uint64_t last_led_us=0;static bool led_on=false;uint64_t period=state.face_seen?100000ULL:500000ULL;if(n-last_led_us>=period){last_led_us=n;led_on=!led_on;gpio_set_level(GPIO_NUM_21,led_on?1:0);}}health();vTaskDelay(pdMS_TO_TICKS(30));}}
}
extern "C" void app_main(void){ESP_LOGI(TAG,"XIAO PET %s boot (LCD %s)",state.diagnostic?"DIAGNOSTIC":"NORMAL",PET_ENABLE_LCD?"on":"off");gpio_set_direction(GPIO_NUM_21,GPIO_MODE_OUTPUT);gpio_set_level(GPIO_NUM_21,0);if(PET_ENABLE_LCD&&init_lcd()&&state.diagnostic)diagnostic_colors();if(!init_servos())ESP_LOGW(TAG,"Servo unavailable; continuing");
  if(!PET_ENABLE_LCD){ESP_LOGI(TAG,"Servo self-test sweep...");for(float a:{90.0f,130.0f,60.0f,90.0f}){pan.current=pan.target=a;tilt.current=tilt.target=a;servo_write(pan);servo_write(tilt);ESP_LOGI(TAG,"SELFTEST servo->%.0f (pan@GPIO%d tilt@GPIO%d)",a,PAN_GPIO,TILT_GPIO);vTaskDelay(pdMS_TO_TICKS(500));}ESP_LOGI(TAG,"Servo self-test done: each of J2/J3 should have swept 90->130->60->90");}
init_camera();if(!init_mic())ESP_LOGW(TAG,"Microphone unavailable; continuing");xTaskCreatePinnedToCore(button_task,"button",3072,nullptr,3,nullptr,0);xTaskCreatePinnedToCore(pet_task,"pet",4096,nullptr,3,nullptr,0);xTaskCreatePinnedToCore(camera_task,"camera",12288,nullptr,5,nullptr,1);xTaskCreate(console_task,"console",4096,nullptr,2,nullptr);}
