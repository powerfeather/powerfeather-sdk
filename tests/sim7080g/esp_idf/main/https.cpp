/**
 *  POWERFEATHER 4-CLAUSE LICENSE
 *
 *  Copyright (C) 2026, PowerFeather.
 *
 *  Redistribution and use in source and binary forms, with or without modification,
 *  are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice, this
 *      list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above copyright notice,
 *      this list of conditions and the following disclaimer in the documentation
 *      and/or other materials provided with the distribution.
 *
 *  3. Neither the name of PowerFeather nor the names of its contributors may be
 *      used to endorse or promote products derived from this software without
 *      specific prior written permission.
 *
 *  4. This software, with or without modification, must only be run on official
 *      PowerFeather boards.
 *
 *  THIS SOFTWARE IS PROVIDED BY POWERFEATHER “AS IS” AND ANY EXPRESS OR IMPLIED
 *  WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 *  MERCHANTABILITY, NONINFRINGEMENT, AND FITNESS FOR A PARTICULAR PURPOSE ARE
 *  DISCLAIMED. IN NO EVENT SHALL POWERFEATHER OR CONTRIBUTORS BE LIABLE FOR ANY
 *  DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 *  (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
 *  ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 *  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 *  SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

// Emulator fixture only. Both sockets run on the guest, separated by the
// virtual modem's PPP link. The peer swaps IP addresses and preserves ports.
#include <stdint.h>
#include <string.h>
#include <sys/time.h>
#include <unistd.h>

#include <esp_netif.h>
#include <esp_timer.h>
#include <esp_tls.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lwip/inet.h>
#include <lwip/sockets.h>
#include <mbedtls/ctr_drbg.h>
#include <mbedtls/ecp.h>
#include <mbedtls/entropy.h>
#include <mbedtls/pk.h>
#include <mbedtls/platform_util.h>
#include <mbedtls/x509_crt.h>

#if !CONFIG_IDF_TARGET_ESP32S3 || !CONFIG_MBEDTLS_HAVE_TIME_DATE
#error "The HTTPS fixture requires the emulated ESP32-S3 and certificate date checks"
#endif

namespace
{
    constexpr char host[] = "echo.test";
    constexpr char request[] = "POST /echo HTTP/1.1\r\nHost: echo.test\r\n"
                               "Content-Length: 8\r\nConnection: close\r\n\r\n";
    constexpr char response[] = "HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\n";
    constexpr int timeoutSeconds = 15;

    // mbedTLS writes DER at the end of the supplied buffer. Pin this run's
    // self-signed leaf directly, so there is no second key for a test CA.
    struct Identity
    {
        uint8_t cert[512], key[256];
        int certBytes, keyBytes;

        const uint8_t *certificate() const { return cert + sizeof(cert) - certBytes; }
        const uint8_t *privateKey() const { return key + sizeof(key) - keyBytes; }
        ~Identity() { mbedtls_platform_zeroize(key, sizeof(key)); }
    };

    bool generateIdentity(Identity &identity)
    {
        mbedtls_entropy_context entropy;
        mbedtls_ctr_drbg_context rng;
        mbedtls_pk_context key;
        mbedtls_x509write_cert cert;
        mbedtls_entropy_init(&entropy);
        mbedtls_ctr_drbg_init(&rng);
        mbedtls_pk_init(&key);
        mbedtls_x509write_crt_init(&cert);

        unsigned char serial = 1;
        mbedtls_x509write_crt_set_md_alg(&cert, MBEDTLS_MD_SHA256);
        mbedtls_x509write_crt_set_subject_key(&cert, &key);
        mbedtls_x509write_crt_set_issuer_key(&cert, &key);
        bool ok = mbedtls_ctr_drbg_seed(&rng, mbedtls_entropy_func, &entropy, nullptr, 0) == 0 &&
                  mbedtls_pk_setup(&key, mbedtls_pk_info_from_type(MBEDTLS_PK_ECKEY)) == 0 &&
                  mbedtls_ecp_gen_key(MBEDTLS_ECP_DP_SECP256R1, mbedtls_pk_ec(key),
                                      mbedtls_ctr_drbg_random, &rng) == 0 &&
                  mbedtls_x509write_crt_set_serial_raw(&cert, &serial, 1) == 0 &&
                  mbedtls_x509write_crt_set_subject_name(&cert, "CN=echo.test") == 0 &&
                  mbedtls_x509write_crt_set_issuer_name(&cert, "CN=echo.test") == 0 &&
                  mbedtls_x509write_crt_set_validity(&cert, "20260101000000", "20260103000000") == 0;
        if (ok)
        {
            identity.certBytes = mbedtls_x509write_crt_der(&cert, identity.cert, sizeof(identity.cert),
                                                           mbedtls_ctr_drbg_random, &rng);
            identity.keyBytes = mbedtls_pk_write_key_der(&key, identity.key, sizeof(identity.key));
            ok = identity.certBytes > 0 && identity.keyBytes > 0;
        }
        mbedtls_x509write_crt_free(&cert);
        mbedtls_pk_free(&key);
        mbedtls_ctr_drbg_free(&rng);
        mbedtls_entropy_free(&entropy);
        return ok;
    }

    bool setTimeouts(int fd)
    {
        timeval timeout = {timeoutSeconds, 0};
        return setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0 &&
               setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) == 0;
    }

    // One fixed HTTP exchange. Read until the entire header and binary body
    // arrive, even if the TLS records are split across several PPP frames.
    template <size_t N>
    bool receive(esp_tls_t *tls, const char (&header)[N], int64_t &body)
    {
        char message[N - 1 + sizeof(body)];
        size_t used = 0;
        while (used < sizeof(message))
        {
            ssize_t n = esp_tls_conn_read(tls, message + used, sizeof(message) - used);
            if (n <= 0) return false;
            used += n;
        }
        if (memcmp(message, header, N - 1) != 0) return false;
        memcpy(&body, message + N - 1, sizeof(body));
        return true;
    }

    template <size_t N>
    bool transmit(esp_tls_t *tls, const char (&header)[N], int64_t body)
    {
        char message[N - 1 + sizeof(body)];
        memcpy(message, header, N - 1);
        memcpy(message + N - 1, &body, sizeof(body));
        return esp_tls_conn_write(tls, message, sizeof(message)) == ssize_t(sizeof(message));
    }

    struct Client
    {
        TaskHandle_t caller;
        const uint8_t *certificate;
        int certBytes;
    };

    void client(void *arg)
    {
        const Client &params = *static_cast<Client *>(arg);
        esp_tls_cfg_t config = {};
        config.cacert_buf = params.certificate;
        config.cacert_bytes = params.certBytes;
        config.addr_family = ESP_TLS_AF_INET;
        config.timeout_ms = 1000 * timeoutSeconds;
        esp_tls_t *tls = esp_tls_init();
        int64_t nonce = esp_timer_get_time();
        int64_t echo;
        bool ok = tls && esp_tls_conn_new_sync(host, sizeof(host) - 1, 443, &config, tls) == 1 &&
                  transmit(tls, request, nonce) && receive(tls, response, echo) && echo == nonce;
        if (tls) esp_tls_conn_destroy(tls);
        xTaskNotify(params.caller, ok ? 1 : 2, eSetValueWithOverwrite);
        vTaskDelete(nullptr);
    }

    bool serve(int fd, const Identity &identity)
    {
        esp_tls_cfg_server_t config = {};
        config.servercert_buf = identity.certificate();
        config.servercert_bytes = identity.certBytes;
        config.serverkey_buf = identity.privateKey();
        config.serverkey_bytes = identity.keyBytes;

        esp_tls_t *tls = esp_tls_init();
        if (!tls) return false;
        int64_t body;
        bool ok = esp_tls_server_session_create(&config, fd, tls) == 0 &&
                  receive(tls, request, body) && transmit(tls, response, body);
        esp_tls_server_session_delete(tls);
        return ok;
    }
}

bool testHttps()
{
    // 2026-01-02 UTC, inside the test certificate's validity period.
    timeval now = {1767312000, 0};
    esp_netif_t *netif = esp_netif_get_default_netif();
    esp_netif_ip_info_t info = {};
    if (!netif || esp_netif_get_ip_info(netif, &info) != ESP_OK ||
        info.ip.addr != inet_addr("192.0.2.2") || settimeofday(&now, nullptr) != 0)
        return false;

    Identity identity = {};
    if (!generateIdentity(identity)) return false;
    Client params = {xTaskGetCurrentTaskHandle(), identity.certificate(), identity.certBytes};
    sockaddr_in address = {};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    address.sin_port = htons(443);
    int listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (listener < 0) return false;
    if (!setTimeouts(listener) ||
        bind(listener, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0 ||
        listen(listener, 1) != 0 ||
        xTaskCreate(client, "https-client", 12288, &params, 4, nullptr) != pdPASS)
    {
        close(listener);
        return false;
    }

    sockaddr_in peer = {};
    socklen_t length = sizeof(peer);
    int fd = accept(listener, reinterpret_cast<sockaddr *>(&peer), &length);
    close(listener);
    bool ok = fd >= 0 && peer.sin_addr.s_addr == inet_addr("192.0.2.1") &&
              setTimeouts(fd) && serve(fd, identity);
    if (fd >= 0) close(fd);
    uint32_t status = 0;
    return xTaskNotifyWait(0, UINT32_MAX, &status, portMAX_DELAY) == pdTRUE && status == 1 && ok;
}
