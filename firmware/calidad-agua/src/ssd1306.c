#include "ssd1306.h"

#include <ctype.h>
#include <string.h>

#define CTRL_CMD  0x00
#define CTRL_DATA 0x40
#define I2C_TIMEOUT_MS 100

// 5x7 font, one byte per column (bit 0 = top row).
// Order: ' ' '!' '-' '.' ':' '0'..'9' 'A'..'Z'
static const uint8_t font5x7[][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // ' '
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // '!'
    {0x08, 0x08, 0x08, 0x08, 0x08}, // '-'
    {0x00, 0x60, 0x60, 0x00, 0x00}, // '.'
    {0x00, 0x36, 0x36, 0x00, 0x00}, // ':'
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // '0'
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // '1'
    {0x42, 0x61, 0x51, 0x49, 0x46}, // '2'
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // '3'
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // '4'
    {0x27, 0x45, 0x45, 0x45, 0x39}, // '5'
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // '6'
    {0x01, 0x71, 0x09, 0x05, 0x03}, // '7'
    {0x36, 0x49, 0x49, 0x49, 0x36}, // '8'
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // '9'
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // 'A'
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // 'B'
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // 'C'
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // 'D'
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // 'E'
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // 'F'
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, // 'G'
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // 'H'
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // 'I'
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // 'J'
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // 'K'
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // 'L'
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // 'M'
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // 'N'
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // 'O'
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // 'P'
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // 'Q'
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // 'R'
    {0x46, 0x49, 0x49, 0x49, 0x31}, // 'S'
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // 'T'
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // 'U'
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // 'V'
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // 'W'
    {0x63, 0x14, 0x08, 0x14, 0x63}, // 'X'
    {0x07, 0x08, 0x70, 0x08, 0x07}, // 'Y'
    {0x61, 0x51, 0x49, 0x45, 0x43}, // 'Z'
};

static int glyph_index(char c)
{
    c = (char)toupper((unsigned char)c);
    if (c == '!') return 1;
    if (c == '-') return 2;
    if (c == '.') return 3;
    if (c == ':') return 4;
    if (c >= '0' && c <= '9') return 5 + (c - '0');
    if (c >= 'A' && c <= 'Z') return 15 + (c - 'A');
    return 0; // Unknown characters are drawn as a space
}

static esp_err_t send_cmds(ssd1306_t *oled, const uint8_t *cmds, size_t len)
{
    uint8_t buf[32];
    if (len + 1 > sizeof(buf)) {
        return ESP_ERR_INVALID_SIZE;
    }
    buf[0] = CTRL_CMD;
    memcpy(&buf[1], cmds, len);
    return i2c_master_transmit(oled->dev, buf, len + 1, I2C_TIMEOUT_MS);
}

esp_err_t ssd1306_init(ssd1306_t *oled, i2c_master_bus_handle_t bus, uint8_t addr)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 400000,
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &dev_cfg, &oled->dev);
    if (err != ESP_OK) {
        return err;
    }

    // Init sequence for a 128x32 panel
    static const uint8_t init_seq[] = {
        0xAE,       // Display off
        0xD5, 0x80, // Clock divide ratio / oscillator frequency
        0xA8, 0x1F, // Multiplex ratio: 32 rows
        0xD3, 0x00, // Display offset
        0x40,       // Start line 0
        0x8D, 0x14, // Charge pump on
        0x20, 0x00, // Horizontal addressing mode
        0xA1,       // Segment remap (flip horizontally)
        0xC8,       // COM scan direction reversed (flip vertically)
        0xDA, 0x02, // COM pins configuration for 128x32
        0x81, 0x8F, // Contrast
        0xD9, 0xF1, // Pre-charge period
        0xDB, 0x40, // VCOMH deselect level
        0xA4,       // Resume from RAM content
        0xA6,       // Normal (non-inverted) display
        0xAF,       // Display on
    };
    err = send_cmds(oled, init_seq, sizeof(init_seq));
    if (err != ESP_OK) {
        return err;
    }

    ssd1306_clear(oled);
    return ssd1306_flush(oled);
}

void ssd1306_clear(ssd1306_t *oled)
{
    memset(oled->fb, 0, sizeof(oled->fb));
}

static void set_pixel(ssd1306_t *oled, int x, int y)
{
    if (x < 0 || x >= SSD1306_WIDTH || y < 0 || y >= SSD1306_HEIGHT) {
        return;
    }
    oled->fb[x + (y / 8) * SSD1306_WIDTH] |= (uint8_t)(1 << (y % 8));
}

void ssd1306_draw_text(ssd1306_t *oled, int x, int y, const char *text, int scale)
{
    if (scale < 1) {
        scale = 1;
    }
    for (; *text != '\0'; text++) {
        const uint8_t *glyph = font5x7[glyph_index(*text)];
        for (int col = 0; col < 5; col++) {
            for (int row = 0; row < 7; row++) {
                if (glyph[col] & (1 << row)) {
                    for (int dx = 0; dx < scale; dx++) {
                        for (int dy = 0; dy < scale; dy++) {
                            set_pixel(oled, x + col * scale + dx, y + row * scale + dy);
                        }
                    }
                }
            }
        }
        x += 6 * scale; // 5 columns + 1 column of spacing
    }
}

esp_err_t ssd1306_flush(ssd1306_t *oled)
{
    // Whole screen: columns 0..127, pages 0..3
    static const uint8_t window[] = {0x21, 0x00, SSD1306_WIDTH - 1,
                                     0x22, 0x00, (SSD1306_HEIGHT / 8) - 1};
    esp_err_t err = send_cmds(oled, window, sizeof(window));
    if (err != ESP_OK) {
        return err;
    }
    oled->tx[0] = CTRL_DATA;
    memcpy(&oled->tx[1], oled->fb, sizeof(oled->fb));
    return i2c_master_transmit(oled->dev, oled->tx, sizeof(oled->tx), I2C_TIMEOUT_MS);
}

int ssd1306_text_width(const char *text, int scale)
{
    int len = (int)strlen(text);
    if (len == 0) {
        return 0;
    }
    if (scale < 1) {
        scale = 1;
    }
    return len * 6 * scale - scale; // No spacing after the last character
}

esp_err_t ssd1306_set_inverted(ssd1306_t *oled, bool inverted)
{
    uint8_t cmd = inverted ? 0xA7 : 0xA6; // 0xA7 = inverse display, 0xA6 = normal display
    return send_cmds(oled, &cmd, 1);
}