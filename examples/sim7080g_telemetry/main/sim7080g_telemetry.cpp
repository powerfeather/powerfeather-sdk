#include <stdio.h>
#include <string.h>
#include <esp_crt_bundle.h>
#include <esp_http_client.h>
#include <esp_netif_sntp.h>
#include <PowerFeather.h>

using namespace PowerFeather;
using Wings::SIM7080G;

// Configure the battery, carrier and receiver in the example's menuconfig menu.
// The receiver must accept a JSON POST and serve a publicly trusted certificate.
constexpr uint16_t capacityMah = CONFIG_TELEMETRY_BATTERY_MAH;
constexpr char apn[] = CONFIG_TELEMETRY_APN;
constexpr char endpoint[] = CONFIG_TELEMETRY_URL;
constexpr uint8_t minimumCharge = 20; // Example application policy, in percent.

// Set the supply jumper and startup policy for this specific Wing.
#ifdef CONFIG_TELEMETRY_BYPASS
constexpr auto supply = SIM7080G::Supply::Bypass;
#else
constexpr auto supply = SIM7080G::Supply::Boost;
#endif

static bool upload(uint8_t charge)
{
    // Establish wall time for certificate validity checks.
    esp_sntp_config_t clock = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    if (esp_netif_sntp_init(&clock) != ESP_OK) return false;
    esp_err_t result = esp_netif_sntp_sync_wait(pdMS_TO_TICKS(30000));
    esp_netif_sntp_deinit();
    if (result != ESP_OK) return false;

    esp_http_client_config_t config = {};
    config.url = endpoint;
    config.method = HTTP_METHOD_POST;
    config.timeout_ms = 30000;
    config.crt_bundle_attach = esp_crt_bundle_attach;
    config.disable_auto_redirect = true;
    esp_http_client_handle_t http = esp_http_client_init(&config);
    if (!http) return false;
    char body[48];
    int size = snprintf(body, sizeof(body), "{\"battery_percent\":%u}", unsigned(charge));
    bool sent = esp_http_client_set_header(http, "Content-Type", "application/json") == ESP_OK &&
                esp_http_client_set_post_field(http, body, size) == ESP_OK &&
                esp_http_client_perform(http) == ESP_OK;
    int status = esp_http_client_get_status_code(http);
    esp_http_client_cleanup(http);
    return sent && status >= 200 && status < 300;
}

extern "C" void app_main()
{
    if (!capacityMah || !apn[0] || strncmp(endpoint, "https://", 8) != 0)
    {
        printf("Set the battery capacity, APN and your own HTTPS endpoint first.\n");
        return;
    }
    uint8_t charge;
    if (Board.init(capacityMah) != Result::Ok || Board.getBatteryCharge(charge) != Result::Ok ||
        charge < minimumCharge)
    {
        printf("Battery charge unavailable or low. Skipping telemetry.\n");
        return;
    }
    if (Board.enable3V3(true) != Result::Ok) return; // Also restore it on RTC wake.

    SIM7080G modem{supply};
#ifdef CONFIG_TELEMETRY_COLD_START
    Result result = modem.startFromKnownOff();
#else
    Result result = modem.attach();
#endif
    if (result != Result::Ok)
    {
        printf("Modem initialization failed (%d). Check its state before retrying.\n", int(result));
        return;
    }

    result = modem.connect(apn);
    if (result == Result::Ok)
    {
        printf("Battery telemetry %s.\n", upload(charge) ? "accepted" : "failed");
    }
    else
    {
        printf("Connection failed (%d).\n", int(result));
    }

    // upload() has closed its sockets. Shutdown ends any remaining PPP
    // session and releases the host resources, leaving shared 3V3 alone.
    SIM7080G::ShutdownReport report;
    if (modem.shutdown(&report) != Result::Ok)
    {
        if (report.powerDown != SIM7080G::PowerDown::Confirmed)
            printf("Shutdown unconfirmed. Verify the modem before restarting.\n");
        if (report.powerDown == SIM7080G::PowerDown::Confirmed &&
            supply == SIM7080G::Supply::Boost && report.latch != Result::Ok)
            printf("Check the boost latch.\n");
        if (report.cleanup != Result::Ok) printf("Host cleanup failed.\n");
    }
}
