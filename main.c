#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2c_master.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_bt_main.h"
#include "rom/ets_sys.h" 


#define LED_ROJO    25
#define LED_VERDE   26
#define LED_AZUL    27
#define BUZZER      32

#define I2C_SDA     21
#define I2C_SCL     22

#define PIN_MOSI    23
#define PIN_MISO    19
#define PIN_SCK     18
#define PIN_CS      5
#define PIN_RST     4


typedef enum {
    ESTADO_BLOQUEADO,
    ESTADO_ACTIVO
} estado_t;

static volatile estado_t estado = ESTADO_BLOQUEADO;
static char ble_mensaje[17] = "Sin mensajes";


static SemaphoreHandle_t ble_mutex;
static SemaphoreHandle_t lcd_mutex; 


static const uint8_t uids_autorizados[][4] = {
    {0x57, 0x29, 0x2C, 0x17},
    {0x39, 0x87, 0x25, 0xA4},
};
#define NUM_UIDS (sizeof(uids_autorizados) / sizeof(uids_autorizados[0]))

// LCD
static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t lcd_handle;
static i2c_master_dev_handle_t rtc_handle;

#define LCD_ADDR        0x27
#define DS1307_ADDR     0x68
#define LCD_BACKLIGHT   0x08
#define LCD_ENABLE      0x04

static void lcd_send_nibble(uint8_t nibble, uint8_t rs) {
    uint8_t data = (nibble << 4) | LCD_BACKLIGHT | (rs ? 0x01 : 0x00);
    
    uint8_t buf[4];
    buf[0] = data;                 
    buf[1] = data | LCD_ENABLE;     
    buf[2] = data | LCD_ENABLE;     
    buf[3] = data;                  

    i2c_master_transmit(lcd_handle, buf, 4, 100); 
    ets_delay_us(50); 
}

static void lcd_send_byte(uint8_t byte, uint8_t rs) {
    lcd_send_nibble(byte >> 4, rs);
    lcd_send_nibble(byte & 0x0F, rs);
    ets_delay_us(50); 
}

static void lcd_cmd(uint8_t cmd) {
    lcd_send_byte(cmd, 0);
   
    if (cmd == 0x01 || cmd == 0x02 || cmd == 0x03) {
        ets_delay_us(2000); 
    }
}

static void lcd_char(char c) {
    lcd_send_byte((uint8_t)c, 1);
}

static void lcd_print(const char *str) {
    while (*str) {
        
        if (*str >= 32 && *str <= 126) {
            lcd_char(*str);
        }
        str++;
    }
}

static void lcd_set_cursor(uint8_t col, uint8_t row) {
    lcd_cmd(row == 0 ? (0x80 + col) : (0xC0 + col));
}

static void lcd_clear(void) {
    lcd_cmd(0x01);
    ets_delay_us(2000); 
}

static void lcd_init(void) {
    vTaskDelay(pdMS_TO_TICKS(100)); 

   
    lcd_send_nibble(0x03, 0); ets_delay_us(5000);
    lcd_send_nibble(0x03, 0); ets_delay_us(200); 
    lcd_send_nibble(0x03, 0); ets_delay_us(200);
    lcd_send_nibble(0x02, 0); ets_delay_us(200);  
    
    lcd_cmd(0x28); 
    lcd_cmd(0x0C); 
    lcd_cmd(0x06); 
    
    lcd_clear();
}

static void lcd_escribir(const char *linea1, const char *linea2) {
    if (lcd_mutex != NULL && xSemaphoreTake(lcd_mutex, portMAX_DELAY) == pdTRUE) {
        lcd_clear();
        lcd_set_cursor(0, 0);
        lcd_print(linea1);
        lcd_set_cursor(0, 1);
        lcd_print(linea2);
        xSemaphoreGive(lcd_mutex);
    }
}


static uint8_t bcd2dec(uint8_t bcd) {
    return (bcd >> 4) * 10 + (bcd & 0x0F);
}

static uint8_t dec2bcd(uint8_t dec) {
    return ((dec / 10) << 4) | (dec % 10);
}

static void rtc_set_time(uint8_t h, uint8_t m, uint8_t s) {
    uint8_t data[4] = {0x00, dec2bcd(s), dec2bcd(m), dec2bcd(h)};
    i2c_master_transmit(rtc_handle, data, 4, 100);
}

static void rtc_get_time(uint8_t *h, uint8_t *m, uint8_t *s) {
    uint8_t reg = 0x00;
    uint8_t data[3];
    i2c_master_transmit_receive(rtc_handle, &reg, 1, data, 3, 100);
    *s = bcd2dec(data[0] & 0x7F);
    *m = bcd2dec(data[1]);
    *h = bcd2dec(data[2] & 0x3F);
}

// i2C
static void i2c_init(void) {
    i2c_master_bus_config_t bus_config = {
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .i2c_port          = I2C_NUM_0,
        .scl_io_num        = I2C_SCL,
        .sda_io_num        = I2C_SDA,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_new_master_bus(&bus_config, &bus_handle);
    i2c_master_bus_reset(bus_handle);
    vTaskDelay(pdMS_TO_TICKS(200));

    i2c_device_config_t lcd_dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = LCD_ADDR,
        .scl_speed_hz    = 50000,
    };
    i2c_master_bus_add_device(bus_handle, &lcd_dev, &lcd_handle);

    i2c_device_config_t rtc_dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = DS1307_ADDR,
        .scl_speed_hz    = 50000,
    };
    i2c_master_bus_add_device(bus_handle, &rtc_dev, &rtc_handle);
}

// RFID 
static spi_device_handle_t spi_handle;

#define RC522_REG_COMMAND       0x01
#define RC522_REG_COM_IRQ       0x04
#define RC522_REG_ERROR         0x06
#define RC522_REG_FIFO_DATA     0x09
#define RC522_REG_FIFO_LEVEL    0x0A
#define RC522_REG_CONTROL       0x0C
#define RC522_REG_BIT_FRAMING   0x0D
#define RC522_REG_MODE          0x11
#define RC522_REG_TX_CONTROL    0x14
#define RC522_REG_TX_ASK        0x15
#define RC522_REG_VERSION       0x37
#define RC522_CMD_IDLE          0x00
#define RC522_CMD_TRANSCEIVE    0x0C
#define RC522_CMD_SOFT_RESET    0x0F

static void rc522_write(uint8_t reg, uint8_t val) {
    spi_transaction_t t = {
        .length    = 16,
        .tx_buffer = (uint8_t[]){(reg << 1) & 0x7E, val},
    };
    spi_device_transmit(spi_handle, &t);
}

static uint8_t rc522_read(uint8_t reg) {
    uint8_t rx[2] = {0};
    spi_transaction_t t = {
        .length    = 16,
        .tx_buffer = (uint8_t[]){((reg << 1) & 0x7E) | 0x80, 0x00},
        .rx_buffer = rx,
    };
    spi_device_transmit(spi_handle, &t);
    return rx[1];
}

static void rc522_set_bit(uint8_t reg, uint8_t mask) {
    rc522_write(reg, rc522_read(reg) | mask);
}

static void rc522_init(void) {
    gpio_set_level(PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(50));
    rc522_write(RC522_REG_COMMAND, RC522_CMD_SOFT_RESET);
    vTaskDelay(pdMS_TO_TICKS(50));
    rc522_write(RC522_REG_TX_ASK,  0x40);
    rc522_write(RC522_REG_MODE,    0x3D);
    rc522_set_bit(RC522_REG_TX_CONTROL, 0x03);
}

static void spi_init(void) {
    gpio_config_t rst_conf = {
        .pin_bit_mask = (1ULL << PIN_RST),
        .mode         = GPIO_MODE_OUTPUT,
    };
    gpio_config(&rst_conf);

    spi_bus_config_t bus_cfg = {
        .mosi_io_num   = PIN_MOSI,
        .miso_io_num   = PIN_MISO,
        .sclk_io_num   = PIN_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO);

    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = 1000000,
        .mode           = 0,
        .spics_io_num   = PIN_CS,
        .queue_size     = 1,
    };
    spi_bus_add_device(SPI2_HOST, &dev_cfg, &spi_handle);
}

static bool rc522_detect_card(void) {
    rc522_write(0x02, 0xB7);
    rc522_write(RC522_REG_COM_IRQ, 0x00);
    rc522_set_bit(RC522_REG_FIFO_LEVEL, 0x80);
    rc522_write(RC522_REG_COMMAND, RC522_CMD_IDLE);
    rc522_write(RC522_REG_BIT_FRAMING, 0x07);
    rc522_write(RC522_REG_FIFO_DATA, 0x26);
    rc522_write(RC522_REG_COMMAND, RC522_CMD_TRANSCEIVE);
    rc522_set_bit(RC522_REG_BIT_FRAMING, 0x80);

    uint16_t timeout = 2000;
    uint8_t irq;
    do {
        irq = rc522_read(RC522_REG_COM_IRQ);
        timeout--;
    } while (timeout && !(irq & 0x30));

    rc522_set_bit(RC522_REG_BIT_FRAMING, 0x80);

    if (!timeout || !(irq & 0x20)) return false;
    if (rc522_read(RC522_REG_ERROR) & 0x1B) return false;
    if (rc522_read(RC522_REG_FIFO_LEVEL) < 2) return false;
    rc522_read(RC522_REG_FIFO_DATA);
    rc522_read(RC522_REG_FIFO_DATA);
    return true;
}

static bool rc522_read_uid(uint8_t *uid, uint8_t *uid_len) {
    rc522_write(0x02, 0xB7);
    rc522_write(RC522_REG_COM_IRQ, 0x00);
    rc522_set_bit(RC522_REG_FIFO_LEVEL, 0x80);
    rc522_write(RC522_REG_COMMAND, RC522_CMD_IDLE);
    rc522_write(RC522_REG_BIT_FRAMING, 0x00);
    rc522_write(RC522_REG_FIFO_DATA, 0x93);
    rc522_write(RC522_REG_FIFO_DATA, 0x20);
    rc522_write(RC522_REG_COMMAND, RC522_CMD_TRANSCEIVE);
    rc522_set_bit(RC522_REG_BIT_FRAMING, 0x80);

    vTaskDelay(pdMS_TO_TICKS(10));

    rc522_write(RC522_REG_BIT_FRAMING, 0x00);
    rc522_write(RC522_REG_COMMAND, RC522_CMD_IDLE);

    uint8_t len = rc522_read(RC522_REG_FIFO_LEVEL);
    if (len == 0) return false;

    *uid_len = len > 4 ? 4 : len;
    for (int i = 0; i < *uid_len; i++)
        uid[i] = rc522_read(RC522_REG_FIFO_DATA);

    return true;
}

static bool uid_autorizado(uint8_t *uid, uint8_t uid_len) {
    if (uid_len != 4) return false;
    for (int i = 0; i < NUM_UIDS; i++) {
        if (memcmp(uid, uids_autorizados[i], 4) == 0)
            return true;
    }
    return false;
}

// LEDs y BUZZER
static void leds_init(void) {
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << LED_ROJO) | (1ULL << LED_VERDE) |
                        (1ULL << LED_AZUL) | (1ULL << BUZZER),
        .mode         = GPIO_MODE_OUTPUT,
    };
    gpio_config(&cfg);
}

static void buzzer_pitido(uint32_t ms) {
    gpio_set_level(BUZZER, 1);
    vTaskDelay(pdMS_TO_TICKS(ms));
    gpio_set_level(BUZZER, 0);
}

static void led_parpadear(int pin, int veces, uint32_t ms) {
    for (int i = 0; i < veces; i++) {
        gpio_set_level(pin, 1);
        vTaskDelay(pdMS_TO_TICKS(ms));
        gpio_set_level(pin, 0);
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
}

// BLE 
static const uint8_t nus_service_uuid128[] = {
    0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0,
    0x93, 0xF3, 0xA3, 0xB5, 0x01, 0x00, 0x40, 0x6E
};
static const uint8_t nus_rx_uuid128[] = {
    0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0,
    0x93, 0xF3, 0xA3, 0xB5, 0x02, 0x00, 0x40, 0x6E
};
static const uint8_t nus_tx_uuid128[] = {
    0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0,
    0x93, 0xF3, 0xA3, 0xB5, 0x03, 0x00, 0x40, 0x6E
};

static uint8_t adv_data[] = {
    0x02, 0x01, 0x06,
    0x09, 0x09, 'P','a','n','e','l','H','M','I',
};

static esp_ble_adv_params_t adv_params = {
    .adv_int_min       = 0x20,
    .adv_int_max       = 0x40,
    .adv_type          = ADV_TYPE_IND,
    .own_addr_type     = BLE_ADDR_TYPE_PUBLIC,
    .channel_map       = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static uint16_t rx_handle = 0;

static const esp_gatts_attr_db_t gatt_db[] = {
    [0] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t*)&((uint16_t){ESP_GATT_UUID_PRI_SERVICE}),
         ESP_GATT_PERM_READ, sizeof(nus_service_uuid128),
         sizeof(nus_service_uuid128), (uint8_t*)nus_service_uuid128}
    },
    [1] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t*)&((uint16_t){ESP_GATT_UUID_CHAR_DECLARE}),
         ESP_GATT_PERM_READ, sizeof(uint8_t),
         sizeof(uint8_t), (uint8_t*)&((uint8_t){ESP_GATT_CHAR_PROP_BIT_WRITE_NR})}
    },
    [2] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_128, (uint8_t*)nus_rx_uuid128,
         ESP_GATT_PERM_WRITE, 20, 0, NULL}
    },
    [3] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t*)&((uint16_t){ESP_GATT_UUID_CHAR_DECLARE}),
         ESP_GATT_PERM_READ, sizeof(uint8_t),
         sizeof(uint8_t), (uint8_t*)&((uint8_t){ESP_GATT_CHAR_PROP_BIT_NOTIFY})}
    },
    [4] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_128, (uint8_t*)nus_tx_uuid128,
         ESP_GATT_PERM_READ, 20, 0, NULL}
    },
    [5] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t*)&((uint16_t){ESP_GATT_UUID_CHAR_CLIENT_CONFIG}),
         ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE, sizeof(uint16_t),
         sizeof(uint16_t), (uint8_t*)&((uint16_t){0x0000})}
    },
};

static void gatts_event_handler(esp_gatts_cb_event_t event,
                                esp_gatt_if_t gatts_if,
                                esp_ble_gatts_cb_param_t *param) {
    switch (event) {
    case ESP_GATTS_REG_EVT:
        esp_ble_gap_set_device_name("PanelHMI");
        esp_ble_gap_config_adv_data_raw(adv_data, sizeof(adv_data));
        esp_ble_gatts_create_attr_tab(gatt_db, gatts_if,
                                      sizeof(gatt_db)/sizeof(gatt_db[0]), 0);
        break;
    case ESP_GATTS_CREAT_ATTR_TAB_EVT:
        if (param->add_attr_tab.status == ESP_GATT_OK) {
            rx_handle = param->add_attr_tab.handles[2];
            esp_ble_gatts_start_service(param->add_attr_tab.handles[0]);
        }
        break;
    case ESP_GATTS_DISCONNECT_EVT:
        esp_ble_gap_start_advertising(&adv_params);
        break;
    case ESP_GATTS_WRITE_EVT:
        if (param->write.handle == rx_handle && estado == ESTADO_ACTIVO) {
            xSemaphoreTake(ble_mutex, portMAX_DELAY);
            memset(ble_mensaje, 0, sizeof(ble_mensaje));
            memcpy(ble_mensaje, param->write.value,
                   param->write.len < 16 ? param->write.len : 16);
            xSemaphoreGive(ble_mutex);
        }
        break;
    default:
        break;
    }
}

static void gap_event_handler(esp_gap_ble_cb_event_t event,
                               esp_ble_gap_cb_param_t *param) {
    if (event == ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT)
        esp_ble_gap_start_advertising(&adv_params);
}

static void ble_init(void) {
    nvs_flash_init();
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    esp_bt_controller_init(&bt_cfg);
    esp_bt_controller_enable(ESP_BT_MODE_BLE);
    esp_bluedroid_init();
    esp_bluedroid_enable();
    esp_ble_gatts_register_callback(gatts_event_handler);
    esp_ble_gap_register_callback(gap_event_handler);
    esp_ble_gatts_app_register(0);
}

static void tarea_lcd(void *arg) {
    char linea2[17];
    uint8_t h, m, s;

    while (1) {
        if (estado == ESTADO_ACTIVO) {
            rtc_get_time(&h, &m, &s);
            snprintf(linea2, sizeof(linea2), "%02d:%02d:%02d", h, m, s);

            xSemaphoreTake(ble_mutex, portMAX_DELAY);
            char msg[17];
            strncpy(msg, ble_mensaje, 16);
            msg[16] = '\0'; // Aseguramos que termine en null
            xSemaphoreGive(ble_mutex);

            lcd_escribir(msg, linea2);
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}


void app_main(void) {
    
    ble_mutex = xSemaphoreCreateMutex();
    lcd_mutex = xSemaphoreCreateMutex(); 

    leds_init();
    i2c_init();
    spi_init();

    vTaskDelay(pdMS_TO_TICKS(500));
    lcd_init();

    
    uint8_t clear_ch[2] = {0x00, 0x00};
    i2c_master_transmit(rtc_handle, clear_ch, 2, 100);
    vTaskDelay(pdMS_TO_TICKS(100));
    rtc_set_time(10, 30, 0);

    rc522_init();
    ble_init();

    // Estado inicial
    gpio_set_level(LED_ROJO, 1);
    gpio_set_level(LED_VERDE, 0);
    gpio_set_level(LED_AZUL, 0);
    lcd_escribir("Panel bloqueado", "Acerque credenc.");

    xTaskCreate(tarea_lcd, "lcd_task", 4096, NULL, 5, NULL);

    uint8_t uid[4];
    uint8_t uid_len;

    while (1) {
        if (rc522_detect_card()) {
            if (rc522_read_uid(uid, &uid_len)) {
                if (uid_autorizado(uid, uid_len)) {
                    if (estado == ESTADO_BLOQUEADO) {
                        // Acceso concedido
                        gpio_set_level(LED_ROJO, 0);
                        gpio_set_level(LED_VERDE, 1);
                        buzzer_pitido(500);

                        uint8_t h, m, s;
                        rtc_get_time(&h, &m, &s);
                        char hora[17];
                        snprintf(hora, sizeof(hora), "%02d:%02d:%02d", h, m, s);
                        lcd_escribir("Acceso concedido", hora);
                        vTaskDelay(pdMS_TO_TICKS(1000));

                        gpio_set_level(LED_VERDE, 0);
                        gpio_set_level(LED_AZUL, 1);

                        xSemaphoreTake(ble_mutex, portMAX_DELAY);
                        strncpy(ble_mensaje, "Sin mensajes", 16);
                        xSemaphoreGive(ble_mutex);

                        estado = ESTADO_ACTIVO;

                    } else {
                        // Cierre de sesion
                        buzzer_pitido(500);
                        gpio_set_level(LED_AZUL, 0);
                        gpio_set_level(LED_ROJO, 1);
                        estado = ESTADO_BLOQUEADO;
                        lcd_escribir("Panel bloqueado", "Acerque credenc.");
                    }

                } else {
                    // Acceso denegado
                    lcd_escribir("Acceso denegado", "UID no registrado");
                    buzzer_pitido(2000);
                    led_parpadear(LED_ROJO, 3, 300);
                    vTaskDelay(pdMS_TO_TICKS(2000));
                    gpio_set_level(LED_ROJO, 1);
                    lcd_escribir("Panel bloqueado", "Acerque credenc.");
                }
            }
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}