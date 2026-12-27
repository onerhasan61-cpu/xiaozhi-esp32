
#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "lamp_controller.h"
#include "led/single_led.h"

#include <esp_log.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <driver/spi_common.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#if defined(LCD_TYPE_ILI9341_SERIAL)
#include "esp_lcd_ili9341.h"
#endif

#if defined(LCD_TYPE_GC9A01_SERIAL)
#include "esp_lcd_gc9a01.h"
static const gc9a01_lcd_init_cmd_t gc9107_lcd_init_cmds[] = {
    {0xfe, (uint8_t[]){0x00}, 0, 0},
    {0xef, (uint8_t[]){0x00}, 0, 0},
    {0xb0, (uint8_t[]){0xc0}, 1, 0},
    {0xb1, (uint8_t[]){0x80}, 1, 0},
    {0xb2, (uint8_t[]){0x27}, 1, 0},
    {0xb3, (uint8_t[]){0x13}, 1, 0},
    {0xb6, (uint8_t[]){0x19}, 1, 0},
    {0xb7, (uint8_t[]){0x05}, 1, 0},
    {0xac, (uint8_t[]){0xc8}, 1, 0},
    {0xab, (uint8_t[]){0x0f}, 1, 0},
    {0x3a, (uint8_t[]){0x05}, 1, 0},
    {0xb4, (uint8_t[]){0x04}, 1, 0},
    {0xa8, (uint8_t[]){0x08}, 1, 0},
    {0xb8, (uint8_t[]){0x08}, 1, 0},
    {0xea, (uint8_t[]){0x02}, 1, 0},
    {0xe8, (uint8_t[]){0x2A}, 1, 0},
    {0xe9, (uint8_t[]){0x47}, 1, 0},
    {0xe7, (uint8_t[]){0x5f}, 1, 0},
    {0xc6, (uint8_t[]){0x21}, 1, 0},
    {0xc7, (uint8_t[]){0x15}, 1, 0},
    {0xf0, (uint8_t[]){0x1D, 0x38, 0x09, 0x4D, 0x92, 0x2F, 0x35, 0x52, 0x1E, 0x0C, 0x04, 0x12, 0x14, 0x1F}, 14, 0},
    {0xf1, (uint8_t[]){0x16, 0x40, 0x1C, 0x54, 0xA9, 0x2D, 0x2E, 0x56, 0x10, 0x0D, 0x0C, 0x1A, 0x14, 0x1E}, 14, 0},
    {0xf4, (uint8_t[]){0x00, 0x00, 0xFF}, 3, 0},
    {0xba, (uint8_t[]){0xFF, 0xFF}, 2, 0},
};
#endif

#define TAG "CompactWifiBoardLCD"
#define PCA9685_SDA_PIN GPIO_NUM_17
#define PCA9685_SCL_PIN GPIO_NUM_18
#define PCA9685_I2C_ADDR 0x40

class Pca9685Legs {
private:
    i2c_master_bus_handle_t bus_handle_ = nullptr;
    i2c_master_dev_handle_t dev_handle_ = nullptr;
    bool initialized_ = false;
    void WriteReg(uint8_t reg, uint8_t val) {
        if (!initialized_) return;
        uint8_t buf[2] = {reg, val};
        i2c_master_transmit(dev_handle_, buf, 2, 100);
    }
public:
    void Init() {
        i2c_master_bus_config_t bus_cfg = {};
        bus_cfg.i2c_port = I2C_NUM_1;
        bus_cfg.sda_io_num = PCA9685_SDA_PIN;
        bus_cfg.scl_io_num = PCA9685_SCL_PIN;
        bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_cfg.glitch_ignore_cnt = 7;
        bus_cfg.flags.enable_internal_pullup = true;
        if (i2c_new_master_bus(&bus_cfg, &bus_handle_) != ESP_OK) return;
        i2c_device_config_t dev_cfg = {};
        dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dev_cfg.device_address = PCA9685_I2C_ADDR;
        dev_cfg.scl_speed_hz = 100000;
        if (i2c_master_bus_add_device(bus_handle_, &dev_cfg, &dev_handle_) != ESP_OK) return;
        initialized_ = true;
        WriteReg(0x00, 0x10);
        WriteReg(0xFE, 121);
        WriteReg(0x00, 0x20);
        vTaskDelay(pdMS_TO_TICKS(10));
        Home();
    }
    void SetServoAngle(uint8_t channel, int angle) {
        if (!initialized_) return;
        if (angle < 0) angle = 0;
        if (angle > 180) angle = 180;
        uint16_t off_val = 102 + (uint16_t)((angle * 410) / 180);
        uint8_t reg = 0x06 + 4 * channel;
        uint8_t data[5] = {reg, 0, 0, (uint8_t)(off_val & 0xFF), (uint8_t)((off_val >> 8) & 0xFF)};
        i2c_master_transmit(dev_handle_, data, 5, 100);
    }
    void Home() {
        for (uint8_t ch = 0; ch < 6; ch++) SetServoAngle(ch, 90);
    }
    void Walk(int steps) {
        for (int s = 0; s < steps; s++) {
            SetServoAngle(2, 65); SetServoAngle(3, 65); SetServoAngle(4, 125); SetServoAngle(5, 125); vTaskDelay(pdMS_TO_TICKS(180));
            SetServoAngle(0, 115); SetServoAngle(1, 115); vTaskDelay(pdMS_TO_TICKS(180));
            SetServoAngle(2, 115); SetServoAngle(3, 115); SetServoAngle(4, 55); SetServoAngle(5, 55); vTaskDelay(pdMS_TO_TICKS(180));
            SetServoAngle(0, 65); SetServoAngle(1, 65); vTaskDelay(pdMS_TO_TICKS(180));
        }
        Home();
    }
    void Dance() {
        for (int i = 0; i < 4; i++) {
            SetServoAngle(2, 55); SetServoAngle(3, 125); SetServoAngle(4, 145); SetServoAngle(5, 145); vTaskDelay(pdMS_TO_TICKS(200));
            SetServoAngle(2, 125); SetServoAngle(3, 55); SetServoAngle(4, 35); SetServoAngle(5, 35); vTaskDelay(pdMS_TO_TICKS(200));
        }
        Home();
    }
    void Wave() {
        SetServoAngle(3, 45);
        for (int i = 0; i < 4; i++) {
            SetServoAngle(4, 150); SetServoAngle(5, 30); vTaskDelay(pdMS_TO_TICKS(180));
            SetServoAngle(4, 90); SetServoAngle(5, 90); vTaskDelay(pdMS_TO_TICKS(180));
        }
        Home();
    }
    void HandsUp() {
        SetServoAngle(4, 165);
        SetServoAngle(5, 15);
    }
};

class CompactWifiBoardLCD : public WifiBoard {
private:
    Button boot_button_;
    LcdDisplay* display_;
    Pca9685Legs legs_;

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_MOSI_PIN;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeLcdDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
#if defined(LCD_TYPE_ILI9341_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(panel_io, &panel_config, &panel));
#elif defined(LCD_TYPE_GC9A01_SERIAL)
        panel_config.vendor_config = (void*)&gc9107_lcd_init_cmds;
        ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(panel_io, &panel_config, &panel));
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));
#endif
        esp_lcd_panel_reset(panel);
        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        display_ = new SpiLcdDisplay(panel_io, panel, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
    }

    void InitializeTools() {
        static LampController lamp(LAMP_GPIO);
        legs_.Init();
        auto& mcp_server = McpServer::GetInstance();
        mcp_server.AddTool("self.otto.walk", "Robotu ileri yurut. Yuru, adim at veya hareket et denince cagir.",
            PropertyList({Property("steps", kPropertyTypeInteger, 4, 1, 10)}),
            [this](const PropertyList& properties) -> ReturnValue {
                legs_.Walk(properties["steps"].value<int>());
                return true;
            });
        mcp_server.AddTool("self.otto.dance", "Robotu dans ettir. Dans et veya oyna denince cagir.",
            PropertyList(), [this](const PropertyList&) -> ReturnValue { legs_.Dance(); return true; });
        mcp_server.AddTool("self.otto.wave", "Robot el sallasin veya kollarini oynatsin. El salla, selam ver veya kollarini oynat denince cagir.",
            PropertyList(), [this](const PropertyList&) -> ReturnValue { legs_.Wave(); return true; });
        mcp_server.AddTool("self.otto.hands_up", "Robot kollarini yukari kaldirsin. Kollarini kaldir veya ellerini kaldir denince cagir.",
            PropertyList(), [this](const PropertyList&) -> ReturnValue { legs_.HandsUp(); return true; });
        mcp_server.AddTool("self.otto.home", "Robotun bacaklarini ve kollarini duzelt.",
            PropertyList(), [this](const PropertyList&) -> ReturnValue { legs_.Home(); return true; });
    }

public:
    CompactWifiBoardLCD() : boot_button_(BOOT_BUTTON_GPIO) {
        InitializeSpi();
        InitializeLcdDisplay();
        InitializeButtons();
        InitializeTools();
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) GetBacklight()->RestoreBrightness();
    }

    virtual Led* GetLed() override { static SingleLed led(BUILTIN_LED_GPIO); return &led; }
    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }
    virtual Display* GetDisplay() override { return display_; }
    virtual Backlight* GetBacklight() override {


if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
return &backlight;
}
return nullptr;
}
};
DECLARE_BOARD(CompactWifiBoardLCD);

