#pragma once

#include <stdint.h>

namespace xiao_pet {

constexpr int LCD_WIDTH = 240;
constexpr int LCD_HEIGHT = 240;
constexpr int LCD_SCK_GPIO = 7;
constexpr int LCD_MOSI_GPIO = 9;
constexpr int LCD_CS_GPIO = 43;
constexpr int LCD_DC_GPIO = 4;
constexpr int LCD_RST_GPIO = -1; // PCB RST is pure pull-up (never driven LOW). Reset handled by
                                  // SWRESET (0x01) in init_lcd() sequence, per ST7789 datasheet.
constexpr int LCD_BL_GPIO = 44;
constexpr int LCD_SPI_CLOCK_HZ = 10 * 1000 * 1000;
constexpr bool LCD_INVERT_COLOR = true;
constexpr bool LCD_BGR_ORDER = false;

// Screen: a known-good ST7789 module is now fitted (replaced the DOA one), so the
// pet-UI build is enabled again. init_lcd() runs at boot (with a color sweep), and
// pet_task draws the face-tracking pet on the LCD every PET_DRAW_INTERVAL_MS.
constexpr bool PET_ENABLE_LCD = true;

constexpr int PAN_GPIO = 1;
constexpr int TILT_GPIO = 2;
constexpr int MODE_BUTTON_GPIO = 8;
constexpr int SERVO_FREQ_HZ = 50;
constexpr int SERVO_MIN_US = 500;
constexpr int SERVO_MAX_US = 2500;
constexpr float PAN_MIN_DEG = 45.0f;
constexpr float PAN_MAX_DEG = 135.0f;
constexpr float TILT_MIN_DEG = 60.0f;
constexpr float TILT_MAX_DEG = 120.0f;
constexpr float PAN_CENTER_DEG = 90.0f;
constexpr float TILT_CENTER_DEG = 90.0f;

// Manual face injection: virtual face lasts this many ms after `face x y w h` command.
// Expressed in ms; the camera_task checks manual_face_until_ms on every frame.
constexpr int MANUAL_FACE_DURATION_MS = 5000;

constexpr int CAMERA_FRAME_WIDTH = 240;
constexpr int CAMERA_FRAME_HEIGHT = 240;
constexpr int TRACK_DEAD_BAND_PX = 6;
constexpr float TRACK_LPF_ALPHA = 0.25f;  // temporal low-pass on detected face center; kills detector jitter -> servo shake
constexpr int FACE_LOST_FRAMES = 16;      // hysteresis: keep "face present" until this many consecutive frames MISS the face; tune live via `flost N`
constexpr float FACE_SCORE_THR = 0.25f;   // detection score threshold; lower = more sensitive (fewer false LOST); tune live via `sthr N`
// Absolute P-control: degrees of servo swing per pixel of face offset.
// Higher gain => servo chases the face harder and uses more of its travel
// (P-control has inherent steady-state error, so a larger gain reduces it).
constexpr float TRACK_PAN_GAIN = 0.55f;   // was 0.30 -> too small a swing
constexpr float TRACK_TILT_GAIN = 0.45f;  // was 0.25 -> tilt travel is only +-30deg, needs a bigger gain
constexpr int TRACK_PAN_SIGN = 1;
constexpr int TRACK_TILT_SIGN = 1;
constexpr uint32_t TRACK_LOG_INTERVAL_MS = 1000;
constexpr uint32_t HEALTH_LOG_INTERVAL_MS = 10000;
constexpr uint32_t PET_DRAW_INTERVAL_MS = 160;
constexpr uint32_t MIC_SAMPLE_INTERVAL_MS = 250;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 35;
constexpr uint32_t BUTTON_SHORT_MAX_MS = 800;
constexpr uint32_t BUTTON_LONG_MAX_MS = 2500;
constexpr int MIC_SAMPLE_RATE = 16000;
constexpr int MIC_DATA_GPIO = 41;
constexpr int MIC_CLK_GPIO = 42;

// XIAO ESP32S3 Sense camera pins. The camera remains connected to the Sense board.
constexpr int CAM_XCLK = 10;
constexpr int CAM_Y8 = 11;
constexpr int CAM_Y7 = 12;
constexpr int CAM_PCLK = 13;
constexpr int CAM_Y6 = 14;
constexpr int CAM_Y2 = 15;
constexpr int CAM_Y5 = 16;
constexpr int CAM_Y3 = 17;
constexpr int CAM_Y4 = 18;
constexpr int CAM_VSYNC = 38;
constexpr int CAM_SIOC = 39;
constexpr int CAM_SIOD = 40;
constexpr int CAM_HREF = 47;
constexpr int CAM_Y9 = 48;

}  // namespace xiao_pet
