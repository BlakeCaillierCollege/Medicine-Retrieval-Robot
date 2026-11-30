#include "server.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdint>

#include "esp_log.h"

#include "MotorController.hpp"
#include "TaskManager.hpp"
#include "page_assets.hpp"
namespace {
    constexpr char TAG[] = "robot_server";
    static char last_command = 'S';
    // ============================================

    //  Web server handlers

    // ============================================
    esp_err_t root_get_handler(httpd_req_t* request) {
        httpd_resp_set_type(request, "text/html");
        return httpd_resp_send(request, page_html, HTTPD_RESP_USE_STRLEN);
    }

    esp_err_t page_js_get_handler(httpd_req_t* request) {
        httpd_resp_set_type(request, "application/javascript");
        return httpd_resp_send(request, page_js, HTTPD_RESP_USE_STRLEN);
    }

    esp_err_t page_css_get_handler(httpd_req_t* request) {
        httpd_resp_set_type(request, "text/css");
        return httpd_resp_send(request, page_css, HTTPD_RESP_USE_STRLEN);
    }
    // ============================================

    // Telemetry handlers

    // ============================================
    esp_err_t PID_start_handler(httpd_req_t* req) {
        auto* task_mgr = static_cast<TaskManager*>(req->user_ctx);
        if (task_mgr == nullptr) {
            return ESP_FAIL;
        }
        task_mgr->PIDsend(true);
        return httpd_resp_send(req, "PID telemetry enabled", HTTPD_RESP_USE_STRLEN);
    }
    esp_err_t PID_stop_handler(httpd_req_t* req) {
        auto* task_mgr = static_cast<TaskManager*>(req->user_ctx);
        if (task_mgr == nullptr) {
            return ESP_FAIL;
        }
        task_mgr->PIDsend(false);
        return httpd_resp_send(req, "PID telemetry disabled", HTTPD_RESP_USE_STRLEN);
    }
    esp_err_t PID_get_handler(httpd_req_t* req) {
        auto* task_mgr = static_cast<TaskManager*>(req->user_ctx);
        if (task_mgr == nullptr) {
            return ESP_FAIL;
        }
        httpd_resp_set_type(req, "application/octet-stream");
        PIDSample samples[16];
        size_t count;
        do {
            count = task_mgr->drainSamples(samples, 16);
            if (count > 0) {
                esp_err_t result = httpd_resp_send_chunk(
                    req, reinterpret_cast<const char*>(samples), count * sizeof(PIDSample));
                if (result != ESP_OK) return result;
            }
        } while (count == 16);
        return httpd_resp_send_chunk(req, nullptr, 0);
    }
    esp_err_t web_telemetry_post_handshake(httpd_req_t* req) {
        auto* task_mgr = static_cast<TaskManager*>(req->user_ctx);
        if (task_mgr == nullptr) return ESP_FAIL;

        const int fd = httpd_req_to_sockfd(req);
        task_mgr->setWsClientFd(fd);
        ESP_LOGI(TAG, "Telemetry WebSocket connected (fd=%d)", fd);
        return ESP_OK;
    }

    esp_err_t web_telemetry_handler(httpd_req_t* req) {
        auto* task_mgr = static_cast<TaskManager*>(req->user_ctx);
        if (task_mgr == nullptr) return ESP_FAIL;

        // Peek at incoming frame header & length.
        httpd_ws_frame_t ws_pkt = {};
        if (httpd_ws_recv_frame(req, &ws_pkt, 0) != ESP_OK) {
            task_mgr->setWsClientFd(-1);
            return ESP_FAIL;
        }

        // 3. Drain payload bytes if present so the socket buffer stays clear
        std::array<uint8_t, 128> rx_buf{};
        if (ws_pkt.len > 0) {
            if (ws_pkt.len >= rx_buf.size()) {
                return ESP_FAIL;
            }
            ws_pkt.payload = rx_buf.data();
            if (httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len) != ESP_OK) {
                task_mgr->setWsClientFd(-1);
                return ESP_FAIL;
            }
        }

        // 4. Handle clean browser disconnect
        if (ws_pkt.type == HTTPD_WS_TYPE_CLOSE) {
            task_mgr->setWsClientFd(-1);
        }

        return ESP_OK; // Always return ESP_OK on all paths!
    }

    // =============================================

    // Robot status handlers

    // =============================================
    esp_err_t status_get_handler(httpd_req_t* req) {
        const char status[] = {last_command, '\0'};
        return httpd_resp_send(req, status, HTTPD_RESP_USE_STRLEN);
    }
    // =============================================

    // Command Handlers

    // =============================================
    esp_err_t velocity_command_handler(httpd_req_t* req) {
        auto* controller = static_cast<MotorController*>(req->user_ctx);
        if (controller == nullptr) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Motor controller unavailable");
            return ESP_FAIL;
        }
        if (req->content_len != 2) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Send linear and turn controls");
            return ESP_OK;
        }

        char command[2];
        size_t received = 0;
        while (received < sizeof(command)) {
            const int n = httpd_req_recv(req, command + received, sizeof(command) - received);
            if (n <= 0) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Incomplete command");
                return ESP_OK;
            }
            received += static_cast<size_t>(n);
        }
        float linear_velocity = 0.0f;
        float angular_velocity = 0.0f;
        switch (command[0]) {
            case 'f':
                linear_velocity = 0.25f;
                break;
            case 's':
                break;
            case 'b':
                linear_velocity = -0.25f;
                break;
            default:
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid linear control");
                return ESP_OK;
        }
        switch (command[1]) {
            case 'l':
                angular_velocity = 1.0f;
                break;
            case 's':
                break;
            case 'r':
                angular_velocity = -1.0f;
                break;
            default:
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid turn control");
                return ESP_OK;
        }

        controller->setVelocity(linear_velocity, angular_velocity);
        last_command = command[0] != 's' ? command[0] : command[1];

        return httpd_resp_send(
            req,
            "saved",
            HTTPD_RESP_USE_STRLEN
        );
    }

    esp_err_t pid_tune_handler(httpd_req_t* req) {
        auto* controller = static_cast<MotorController*>(req->user_ctx);
        if (controller == nullptr) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Motor controller unavailable");
            return ESP_OK;
        }
        char body[96];
        if (req->content_len <= 0 || req->content_len >= sizeof(body)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid tuning command length");
            return ESP_OK;
        }
        size_t received = 0;
        while (received < req->content_len) {
            const int n = httpd_req_recv(req, body + received, req->content_len - received);
            if (n <= 0) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Incomplete tuning command");
                return ESP_OK;
            }
            received += static_cast<size_t>(n);
        }
        body[received] = '\0';
        unsigned motor_id = 0;
        float kp = 0.0f, ki = 0.0f, kd = 0.0f, target = 0.0f;
        int parsed_length = 0;
        if (std::sscanf(body, "%u,%f,%f,%f,%f%n", &motor_id, &kp, &ki, &kd,
                        &target, &parsed_length) != 5 ||
            parsed_length != static_cast<int>(received) || motor_id > 1 ||
            !std::isfinite(kp) || !std::isfinite(ki) ||
            !std::isfinite(kd) || !std::isfinite(target) ||
            kp < 0.0f || kp > 5.0f || ki < 0.0f || ki > 10.0f ||
            kd < 0.0f || kd > 0.5f || target < 0.0f || target > 0.25f) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid tuning values");
            return ESP_OK;
        }
        controller->setTuningCommand(static_cast<uint8_t>(motor_id), target, kp, ki, kd);
        return httpd_resp_send(req, "tuning", HTTPD_RESP_USE_STRLEN);
    }

    esp_err_t pid_tune_stop_handler(httpd_req_t* req) {
        auto* controller = static_cast<MotorController*>(req->user_ctx);
        if (controller == nullptr) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Motor controller unavailable");
            return ESP_OK;
        }
        controller->setVelocity(0.0f, 0.0f);
        return httpd_resp_send(req, "stopped", HTTPD_RESP_USE_STRLEN);
    }
}

httpd_handle_t start_webserver(TaskManager* task_mgr) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 12;
    httpd_handle_t server = nullptr;
    // boots up the server with the default configuration
    esp_err_t result = httpd_start(&server, &config);
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP server: %s", esp_err_to_name(result));
        return nullptr;
    }
    // adds the root handler
    httpd_uri_t root = {};
    root.uri = "/";
    root.method = HTTP_GET;
    root.handler = root_get_handler;
    result = httpd_register_uri_handler(server, &root);
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register root page: %s", esp_err_to_name(result));
        httpd_stop(server);
        return nullptr;
    }

    // this is the handler for the functions of the buttons
    httpd_uri_t page_js = {};
    page_js.uri = "/page.js";
    page_js.method = HTTP_GET;
    page_js.handler = page_js_get_handler;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &page_js));

    // this is the handler for the look of the page (other than text)
    httpd_uri_t page_css = {};
    page_css.uri = "/page.css";
    page_css.method = HTTP_GET;
    page_css.handler = page_css_get_handler;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &page_css));

    httpd_uri_t status = {};
    status.uri = "/status";
    status.method = HTTP_GET;
    status.handler = status_get_handler;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &status));

    /// @brief Register the PID telemetry handlers
    httpd_uri_t PID_enable = {};
    PID_enable.uri = "/PID/start";
    PID_enable.method = HTTP_POST;
    PID_enable.handler = PID_start_handler;
    PID_enable.user_ctx = task_mgr;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &PID_enable));
    httpd_uri_t PID_disable = {};
    PID_disable.uri = "/PID/stop";
    PID_disable.method = HTTP_POST;
    PID_disable.handler = PID_stop_handler;
    PID_disable.user_ctx = task_mgr;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &PID_disable));
    httpd_uri_t PID_status = {};
    PID_status.uri = "/PID/get";
    PID_status.method = HTTP_GET;
    PID_status.handler = PID_get_handler;
    PID_status.user_ctx = task_mgr;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &PID_status));

    task_mgr->setServerHandle(server);
    httpd_uri_t web_telemetry = {};
    web_telemetry.uri          = "/telemetry";
    web_telemetry.method       = HTTP_GET;
    web_telemetry.handler      = web_telemetry_handler;
    web_telemetry.ws_post_handshake_cb = web_telemetry_post_handshake;
    web_telemetry.user_ctx     = task_mgr;
    web_telemetry.is_websocket = true;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &web_telemetry));

    httpd_uri_t command_velocity = {};
    command_velocity.uri = "/command/velocity";
    command_velocity.method = HTTP_POST;
    command_velocity.handler = velocity_command_handler;
    command_velocity.user_ctx = &task_mgr->getController(); // Pass the MotorController instance to the handler
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &command_velocity));

    httpd_uri_t pid_tune = {};
    pid_tune.uri = "/PID/tune";
    pid_tune.method = HTTP_POST;
    pid_tune.handler = pid_tune_handler;
    pid_tune.user_ctx = &task_mgr->getController();
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &pid_tune));

    httpd_uri_t pid_tune_stop = {};
    pid_tune_stop.uri = "/PID/tune/stop";
    pid_tune_stop.method = HTTP_POST;
    pid_tune_stop.handler = pid_tune_stop_handler;
    pid_tune_stop.user_ctx = &task_mgr->getController();
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &pid_tune_stop));

    ESP_LOGI(TAG, "HTTP server listening on port %d", config.server_port);
    return server;
}
