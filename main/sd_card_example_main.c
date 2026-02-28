/*
 * UART to SD Card Logger
 *
 * ESP32-S3 DevKitC1 ile Catalex MicroSD Card Adapter (SPI) kullanarak
 * harici bir kartın UART çıkışını dinleyip SD karta loglayan uygulama.
 *
 * Bağlantılar (ESP32-S3 varsayılan):
 *   SD Kart (SPI):  MOSI=GPIO4, MISO=GPIO5, CLK=GPIO2, CS=GPIO8
 *   UART Dinleme:   RX=GPIO16,  TX=GPIO17
 *
 * This example code is in the Public Domain (or CC0 licensed, at your option.)
 */

#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include <sys/unistd.h>
#include <sys/stat.h>
#include <dirent.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "led_strip.h"

static const char *TAG = "uart_logger";

#define MOUNT_POINT "/sdcard"

// ---------- Dahili RGB LED (WS2812) ----------
#define LED_STRIP_GPIO      CONFIG_LOGGER_LED_GPIO
#define LED_STRIP_NUM_LEDS  1

static led_strip_handle_t s_led_strip = NULL;

typedef enum {
    LED_STATUS_INIT,        // Mavi: Başlatılıyor
    LED_STATUS_READY,       // Yeşil sabit: Logger hazır, veri bekleniyor
    LED_STATUS_LOGGING,     // Yeşil yanıp sönen: Aktif veri akışı var
    LED_STATUS_SYNCING,     // Turuncu: SD karta sync ediliyor
    LED_STATUS_ERROR,       // Kırmızı: Hata
} led_status_t;

static volatile led_status_t s_led_status = LED_STATUS_INIT;
static volatile bool s_data_activity = false;  // UART'tan veri geldi mi?

// ---------- SPI SD Kart pin tanımları (menuconfig'den değiştirilebilir) ----------
#define PIN_NUM_MISO  CONFIG_EXAMPLE_PIN_MISO
#define PIN_NUM_MOSI  CONFIG_EXAMPLE_PIN_MOSI
#define PIN_NUM_CLK   CONFIG_EXAMPLE_PIN_CLK
#define PIN_NUM_CS    CONFIG_EXAMPLE_PIN_CS

// ---------- UART yapılandırma (menuconfig'den değiştirilebilir) ----------
#define LOGGER_UART_PORT_NUM    UART_NUM_1
#define LOGGER_UART_TX_PIN      CONFIG_LOGGER_UART_TX_PIN
#define LOGGER_UART_RX_PIN      CONFIG_LOGGER_UART_RX_PIN
#define LOGGER_UART_BAUD_RATE   CONFIG_LOGGER_UART_BAUD_RATE

#define UART_RX_BUF_SIZE        (2048)
#define LOG_WRITE_BUF_SIZE      (4096)
#define LOG_FLUSH_INTERVAL_MS   CONFIG_LOGGER_FLUSH_INTERVAL_MS
#define LOG_MAX_FILE_SIZE_KB    CONFIG_LOGGER_MAX_FILE_SIZE_KB

// ---------- Global değişkenler ----------
static FILE *s_log_file = NULL;
static SemaphoreHandle_t s_file_mutex = NULL;
static bool s_logging_active = false;
static uint32_t s_total_bytes_written = 0;
static char s_current_log_path[64] = {0};  // Mevcut log dosya yolu (reopen için)

// ========================== LED FONKSİYONLARI ==========================

/**
 * @brief Dahili RGB LED'i başlatır (WS2812, GPIO48).
 */
static void init_led(void)
{
    led_strip_config_t strip_config = {
        .strip_gpio_num = LED_STRIP_GPIO,
        .max_leds = LED_STRIP_NUM_LEDS,
        .led_model = LED_MODEL_WS2812,
        .flags.invert_out = false,
    };
    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000, // 10 MHz
        .flags.with_dma = false,
    };
    esp_err_t ret = led_strip_new_rmt_device(&strip_config, &rmt_config, &s_led_strip);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "RGB LED başlatılamadı (GPIO%d): %s", LED_STRIP_GPIO, esp_err_to_name(ret));
        s_led_strip = NULL;  // LED olmadan devam et
        return;
    }
    led_strip_clear(s_led_strip);
    ESP_LOGI(TAG, "RGB LED başlatıldı (GPIO%d)", LED_STRIP_GPIO);
}

/**
 * @brief LED rengini ayarlar (r, g, b: 0-255)
 */
static void led_set_color(uint8_t r, uint8_t g, uint8_t b)
{
    if (s_led_strip) {
        led_strip_set_pixel(s_led_strip, 0, r, g, b);
        led_strip_refresh(s_led_strip);
    }
}

/**
 * @brief LED'i söndürür.
 */
static void led_off(void)
{
    if (s_led_strip) {
        led_strip_clear(s_led_strip);
    }
}

/**
 * @brief LED durum göstergesi task'ı.
 *        Mavi=init, Yeşil sabit=hazır, Yeşil blink=veri akışı,
 *        Turuncu=sync, Kırmızı=hata
 */
static void led_status_task(void *arg)
{
    bool blink_on = false;

    while (1) {
        switch (s_led_status) {
        case LED_STATUS_INIT:
            led_set_color(0, 0, 30);   // Mavi (düşük parlaklık)
            break;

        case LED_STATUS_READY:
            if (s_data_activity) {
                // Veri gelmiş → kısa yeşil blink
                s_data_activity = false;
                led_set_color(0, 40, 0);
                vTaskDelay(pdMS_TO_TICKS(50));
                led_set_color(0, 8, 0);
            } else {
                led_set_color(0, 8, 0);    // Sabit sönük yeşil
            }
            break;

        case LED_STATUS_LOGGING:
            // Aktif veri akışı → hızlı yeşil yanıp sönme
            blink_on = !blink_on;
            if (blink_on) {
                led_set_color(0, 40, 0);   // Parlak yeşil
            } else {
                led_set_color(0, 5, 0);    // Çok sönük yeşil
            }
            break;

        case LED_STATUS_SYNCING:
            led_set_color(40, 20, 0);  // Turuncu
            break;

        case LED_STATUS_ERROR:
            // Kırmızı yanıp sönme
            blink_on = !blink_on;
            if (blink_on) {
                led_set_color(40, 0, 0);
            } else {
                led_off();
            }
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

// ========================== LOG FONKSİYONLARI ==========================

/**
 * @brief Mevcut log dosyalarını tarayarak bir sonraki dosya numarasını bulur.
 *        Dosya adı formatı: log_001.txt, log_002.txt, ...
 */
static int find_next_log_number(void)
{
    int max_num = 0;
    DIR *dir = opendir(MOUNT_POINT);
    if (dir == NULL) {
        ESP_LOGW(TAG, "Dizin açılamadı, 1'den başlanıyor");
        return 1;
    }

    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL) {
        // FAT dosya sistemi isimleri büyük harfe çevirir (LOG_001.TXT)
        // Karşılaştırma için küçük harfe dönüştür
        char name_lower[64];
        strncpy(name_lower, entry->d_name, sizeof(name_lower) - 1);
        name_lower[sizeof(name_lower) - 1] = '\0';
        for (int i = 0; name_lower[i]; i++) {
            name_lower[i] = tolower((unsigned char)name_lower[i]);
        }

        int num = 0;
        if (sscanf(name_lower, "log_%d.txt", &num) == 1) {
            if (num > max_num) {
                max_num = num;
            }
        }
    }
    closedir(dir);
    ESP_LOGI(TAG, "Mevcut en yüksek log numarası: %d, yeni dosya: %d", max_num, max_num + 1);
    return max_num + 1;
}

/**
 * @brief Yeni bir log dosyası oluşturur ve açar (append modunda).
 */
static esp_err_t open_new_log_file(void)
{
    int log_num = find_next_log_number();
    char filepath[64];
    snprintf(filepath, sizeof(filepath), MOUNT_POINT "/log_%03d.txt", log_num);

    ESP_LOGI(TAG, "Yeni log dosyası açılıyor: %s", filepath);
    s_log_file = fopen(filepath, "a");
    if (s_log_file == NULL) {
        ESP_LOGE(TAG, "Log dosyası açılamadı: %s", filepath);
        return ESP_FAIL;
    }

    // stdio buffer'ı devre dışı bırak - her fwrite doğrudan VFS'e gitsin
    setvbuf(s_log_file, NULL, _IONBF, 0);

    // Mevcut dosya yolunu sakla (reopen için)
    strncpy(s_current_log_path, filepath, sizeof(s_current_log_path) - 1);

    // Dosyanın başına başlık yaz
    fprintf(s_log_file, "=== UART Log Başlangıç | Baud: %d ===\n", LOGGER_UART_BAUD_RATE);
    fflush(s_log_file);
    fsync(fileno(s_log_file));

    s_total_bytes_written = 0;
    ESP_LOGI(TAG, "Log dosyası hazır: %s", filepath);
    return ESP_OK;
}

/**
 * @brief Dosya boyut limitine ulaşıldıysa yeni dosyaya geçer.
 */
static esp_err_t rotate_log_file_if_needed(void)
{
    uint32_t max_bytes = (uint32_t)LOG_MAX_FILE_SIZE_KB * 1024;
    if (max_bytes > 0 && s_total_bytes_written >= max_bytes) {
        ESP_LOGI(TAG, "Dosya boyut limiti aşıldı (%lu KB), yeni dosyaya geçiliyor...",
                 (unsigned long)(s_total_bytes_written / 1024));
        if (s_log_file) {
            fprintf(s_log_file, "\n=== Log dosyası boyut limiti, devam eden dosyaya bakın ===\n");
            fclose(s_log_file);
            s_log_file = NULL;
        }
        return open_new_log_file();
    }
    return ESP_OK;
}

/**
 * @brief UART'tan veri okuyarak SD karta yazan ana task.
 */
static void uart_logger_task(void *arg)
{
    uint8_t *rx_buffer = (uint8_t *)malloc(UART_RX_BUF_SIZE);
    if (rx_buffer == NULL) {
        ESP_LOGE(TAG, "UART RX buffer tahsis edilemedi");
        vTaskDelete(NULL);
        return;
    }

    TickType_t last_flush_tick = xTaskGetTickCount();
    bool has_unflushed_data = false;

    ESP_LOGI(TAG, "UART logger task başlatıldı (UART%d, RX=GPIO%d, %d baud)",
             LOGGER_UART_PORT_NUM, LOGGER_UART_RX_PIN, LOGGER_UART_BAUD_RATE);

    while (s_logging_active) {
        // UART'tan veri oku (100ms timeout ile bloklanır)
        int len = uart_read_bytes(LOGGER_UART_PORT_NUM, rx_buffer, UART_RX_BUF_SIZE,
                                  pdMS_TO_TICKS(100));

        if (len > 0) {
            // Yazdırılabilir karakter filtresi:
            // Hedef kart reset alınca boot ROM 74880 baud'da çıkış verir,
            // bu da 115200'de garbled karakter olarak gelir. Bunları filtrele.
            int filtered_len = 0;
            for (int i = 0; i < len; i++) {
                uint8_t c = rx_buffer[i];
                // Yazdırılabilir ASCII, newline, carriage return, tab ve ANSI escape (\033) koru
                if (c == '\n' || c == '\r' || c == '\t' || c == '\033' ||
                    (c >= 0x20 && c <= 0x7E)) {
                    rx_buffer[filtered_len++] = c;
                }
                // Diğer her şey (0x80-0xFF garbled, kontrol karakterleri vb.) atılır
            }

            if (filtered_len > 0) {
                xSemaphoreTake(s_file_mutex, portMAX_DELAY);
                if (s_log_file != NULL) {
                    size_t written = fwrite(rx_buffer, 1, filtered_len, s_log_file);
                    s_total_bytes_written += written;
                    has_unflushed_data = true;

                    // LED: veri aktif
                    s_data_activity = true;
                    s_led_status = LED_STATUS_LOGGING;

                    // Dosya rotasyonu kontrol et
                    rotate_log_file_if_needed();
                }
                xSemaphoreGive(s_file_mutex);
            }

            // Debug: Alınan veriyi konsola da yazdır
            ESP_LOGD(TAG, "UART: %d byte alındı, %d byte filtrelendi, toplam: %lu byte",
                     len, filtered_len, (unsigned long)s_total_bytes_written);
        }

        // Periyodik sync - dosyayı kapat/aç ile FAT tablosunu güncelle
        TickType_t now = xTaskGetTickCount();
        if (has_unflushed_data &&
            (now - last_flush_tick) >= pdMS_TO_TICKS(LOG_FLUSH_INTERVAL_MS)) {
            xSemaphoreTake(s_file_mutex, portMAX_DELAY);
            if (s_log_file != NULL) {
                s_led_status = LED_STATUS_SYNCING;

                // 1) stdio buffer -> VFS
                fflush(s_log_file);
                // 2) VFS -> SD kart (FAT tablosu dahil)
                fsync(fileno(s_log_file));

                // 3) Dosyayı kapat ve tekrar aç (en güvenilir yöntem)
                //    FAT directory entry kesin güncellenir
                fclose(s_log_file);
                s_log_file = fopen(s_current_log_path, "a");
                if (s_log_file != NULL) {
                    setvbuf(s_log_file, NULL, _IONBF, 0);
                }

                s_led_status = LED_STATUS_READY;

                ESP_LOGI(TAG, "Log sync edildi: %lu bytes (%.1f KB)",
                         (unsigned long)s_total_bytes_written,
                         (float)s_total_bytes_written / 1024.0f);
            }
            xSemaphoreGive(s_file_mutex);
            last_flush_tick = now;
            has_unflushed_data = false;
        }
    }

    // Task sonlanırken dosyayı sync edip kapat
    xSemaphoreTake(s_file_mutex, portMAX_DELAY);
    if (s_log_file != NULL) {
        fflush(s_log_file);
        fsync(fileno(s_log_file));
        fclose(s_log_file);
        s_log_file = NULL;
        ESP_LOGI(TAG, "Log dosyası kapatıldı, toplam: %lu bytes", (unsigned long)s_total_bytes_written);
    }
    xSemaphoreGive(s_file_mutex);

    free(rx_buffer);
    ESP_LOGI(TAG, "UART logger task sonlandı");
    vTaskDelete(NULL);
}

/**
 * @brief UART sürücüsünü yapılandırır ve başlatır.
 */
static esp_err_t init_uart(void)
{
    const uart_config_t uart_config = {
        .baud_rate  = LOGGER_UART_BAUD_RATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t ret = uart_driver_install(LOGGER_UART_PORT_NUM, UART_RX_BUF_SIZE * 2, 0, 0, NULL, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "UART driver kurulumu başarısız: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = uart_param_config(LOGGER_UART_PORT_NUM, &uart_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "UART parametre yapılandırması başarısız: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = uart_set_pin(LOGGER_UART_PORT_NUM, LOGGER_UART_TX_PIN, LOGGER_UART_RX_PIN,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "UART pin yapılandırması başarısız: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "UART%d başlatıldı: TX=GPIO%d, RX=GPIO%d, Baud=%d",
             LOGGER_UART_PORT_NUM, LOGGER_UART_TX_PIN, LOGGER_UART_RX_PIN, LOGGER_UART_BAUD_RATE);
    return ESP_OK;
}

/**
 * @brief SD kartı SPI üzerinden bağlar ve FAT dosya sistemini mount eder.
 */
static esp_err_t init_sd_card(sdmmc_card_t **out_card)
{
    esp_err_t ret;

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
#ifdef CONFIG_EXAMPLE_FORMAT_IF_MOUNT_FAILED
        .format_if_mount_failed = true,
#else
        .format_if_mount_failed = false,
#endif
        .max_files = 5,
        .allocation_unit_size = 16 * 1024
    };

    const char mount_point[] = MOUNT_POINT;
    ESP_LOGI(TAG, "SD kart başlatılıyor (SPI)...");

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_NUM_MOSI,
        .miso_io_num = PIN_NUM_MISO,
        .sclk_io_num = PIN_NUM_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4000,
    };

    ret = spi_bus_initialize(host.slot, &bus_cfg, SDSPI_DEFAULT_DMA);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI bus başlatılamadı: %s", esp_err_to_name(ret));
        return ret;
    }

    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.gpio_cs = PIN_NUM_CS;
    slot_config.host_id = host.slot;

    ESP_LOGI(TAG, "Dosya sistemi mount ediliyor...");
    ESP_LOGI(TAG, "SPI Pinleri -> MOSI:%d  MISO:%d  CLK:%d  CS:%d",
             PIN_NUM_MOSI, PIN_NUM_MISO, PIN_NUM_CLK, PIN_NUM_CS);

    ret = esp_vfs_fat_sdspi_mount(mount_point, &host, &slot_config, &mount_config, out_card);
    if (ret != ESP_OK) {
        if (ret == ESP_FAIL) {
            ESP_LOGE(TAG, "Dosya sistemi mount edilemedi. "
                     "Kartı formatlamak için CONFIG_EXAMPLE_FORMAT_IF_MOUNT_FAILED seçeneğini aktifleştirin.");
        } else {
            ESP_LOGE(TAG, "Kart başlatılamadı (%s). "
                     "SD kart hatlarında pull-up dirençleri olduğundan emin olun.", esp_err_to_name(ret));
        }
        return ret;
    }

    ESP_LOGI(TAG, "Dosya sistemi başarıyla mount edildi!");
    sdmmc_card_print_info(stdout, *out_card);
    return ESP_OK;
}

void app_main(void)
{
    sdmmc_card_t *card = NULL;

    // 0. LED'i başlat (ilk iş — kullanıcı hemen mavi LED görür)
    init_led();
    s_led_status = LED_STATUS_INIT;
    xTaskCreate(led_status_task, "led_status", 2048, NULL, 3, NULL);

    // 1. SD kartı başlat
    esp_err_t ret = init_sd_card(&card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SD kart başlatılamadı, uygulama durduruluyor");
        s_led_status = LED_STATUS_ERROR;
        return;
    }

    // 2. UART'ı başlat
    ret = init_uart();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "UART başlatılamadı, uygulama durduruluyor");
        s_led_status = LED_STATUS_ERROR;
        esp_vfs_fat_sdcard_unmount(MOUNT_POINT, card);
        return;
    }

    // 3. Mutex oluştur
    s_file_mutex = xSemaphoreCreateMutex();
    if (s_file_mutex == NULL) {
        ESP_LOGE(TAG, "Mutex oluşturulamadı");
        s_led_status = LED_STATUS_ERROR;
        esp_vfs_fat_sdcard_unmount(MOUNT_POINT, card);
        return;
    }

    // 4. Log dosyasını aç
    ret = open_new_log_file();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Log dosyası açılamadı, uygulama durduruluyor");
        s_led_status = LED_STATUS_ERROR;
        esp_vfs_fat_sdcard_unmount(MOUNT_POINT, card);
        return;
    }

    // 5. Logger task'ı başlat
    s_logging_active = true;
    BaseType_t task_ret = xTaskCreate(uart_logger_task, "uart_logger", 4096, NULL, 5, NULL);
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "Logger task oluşturulamadı");
        s_led_status = LED_STATUS_ERROR;
        fclose(s_log_file);
        esp_vfs_fat_sdcard_unmount(MOUNT_POINT, card);
        return;
    }

    // Başarılı — LED'i hazır moduna al
    s_led_status = LED_STATUS_READY;

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "  UART SD Kart Logger Aktif!");
    ESP_LOGI(TAG, "  UART%d RX (GPIO%d) dinleniyor...", LOGGER_UART_PORT_NUM, LOGGER_UART_RX_PIN);
    ESP_LOGI(TAG, "  Baud Rate: %d", LOGGER_UART_BAUD_RATE);
    ESP_LOGI(TAG, "  Flush aralığı: %d ms", LOG_FLUSH_INTERVAL_MS);
    ESP_LOGI(TAG, "  Maks dosya boyutu: %d KB", LOG_MAX_FILE_SIZE_KB);
    ESP_LOGI(TAG, "========================================");

    // Ana döngü: Durum bilgisi yazdır
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10000)); // Her 10 saniyede bir durum bilgisi
        xSemaphoreTake(s_file_mutex, portMAX_DELAY);
        ESP_LOGI(TAG, "[Durum] Toplam loglanmış: %lu bytes (%.1f KB)",
                 (unsigned long)s_total_bytes_written,
                 (float)s_total_bytes_written / 1024.0f);
        xSemaphoreGive(s_file_mutex);
    }

    // Buraya normalde ulaşılmaz, ama temizlik kodu:
    // s_logging_active = false;
    // vTaskDelay(pdMS_TO_TICKS(500));
    // fclose(s_log_file);
    // esp_vfs_fat_sdcard_unmount(MOUNT_POINT, card);
    // ESP_LOGI(TAG, "Kart unmount edildi, logger durduruldu");
}
