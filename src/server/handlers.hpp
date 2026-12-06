#pragma once
#include "esp_log.h"
#include <array>
#include <cstdint>
#include "esp_log.h"
#include "MotorController.hpp"
#include "TaskManager.hpp"
#include "page_assets.hpp"



namespace serverConstants {
    constexpr char TAG[] = "robot_server";
}
namespace serverHelpers {
    template <typename Sample>
    esp_err_t send_samples(httpd_req_t* req, Telemetry& telemetry,
                           size_t (Telemetry::*drain)(Sample*, size_t)) {
        Sample samples[16];
        size_t count;
        do {
            count = (telemetry.*drain)(samples, 16);
            if (count > 0) {
                const esp_err_t result = httpd_resp_send_chunk(
                    req, reinterpret_cast<const char*>(samples), count * sizeof(Sample));
                if (result != ESP_OK) return result;
            }
        } while (count == 16);
        return httpd_resp_send_chunk(req, nullptr, 0);
    }
}

namespace handlers {

    // ============================================

    //  Web server handlers

    // ============================================
    esp_err_t control_page_get_handler(httpd_req_t* request) {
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
    esp_err_t telemetry_select_handler(httpd_req_t* req) {
        TaskManager* task_mgr = static_cast<TaskManager*>(req->user_ctx);
        if (task_mgr == nullptr) {
            return ESP_FAIL;
        }
        if (req->content_len == 0 || req->content_len > 16) {
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid telemetry type");
        }
        char buf[17];
        size_t received = 0;
        while (received < req->content_len) {
            const int ret = httpd_req_recv(req, buf + received, req->content_len - received);
            if (ret <= 0) {
                return ESP_FAIL;
            }
            received += static_cast<size_t>(ret);
        }
        buf[received] = '\0';
        if (!task_mgr->getTelemetry().selectStream(buf)) {
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Unknown telemetry type");
        }
        httpd_resp_set_type(req, "text/plain");
        return httpd_resp_send(req, "Telemetry selection endpoint", HTTPD_RESP_USE_STRLEN);
    }
    esp_err_t telemetry_start_handler(httpd_req_t* req) {
        auto* task_mgr = static_cast<TaskManager*>(req->user_ctx);
        if (task_mgr == nullptr) {
            return ESP_FAIL;
        }
        task_mgr->getTelemetry().setEnabled(true);
        return httpd_resp_send(req, "Telemetry enabled", HTTPD_RESP_USE_STRLEN);
    }
    esp_err_t telemetry_stop_handler(httpd_req_t* req) {
        auto* task_mgr = static_cast<TaskManager*>(req->user_ctx);
        if (task_mgr == nullptr) {
            return ESP_FAIL;
        }
        task_mgr->getTelemetry().setEnabled(false);
        return httpd_resp_send(req, "Telemetry disabled", HTTPD_RESP_USE_STRLEN);
    }
    esp_err_t telemetry_get_handler(httpd_req_t* req) {
        auto* task_mgr = static_cast<TaskManager*>(req->user_ctx);
        if (task_mgr == nullptr) {
            return ESP_FAIL;
        }
        httpd_resp_set_type(req, "application/octet-stream");
        Telemetry& telemetry = task_mgr->getTelemetry();
        switch (telemetry.selectedStream()) {
            case TelemetryStream::Pid:
                return serverHelpers::send_samples(req, telemetry, &Telemetry::drainPIDValues);
            case TelemetryStream::Accelerometer:
                return serverHelpers::send_samples(req, telemetry, &Telemetry::drainAccelerometerValues);
            case TelemetryStream::Gyroscope:
                return serverHelpers::send_samples(req, telemetry, &Telemetry::drainGyroscopeValues);
        }
        return ESP_FAIL;
    }
    // ============================================

    // Websocket handlers

    // ============================================
    esp_err_t websocket_client_connected(httpd_req_t* req) {
        auto* task_mgr = static_cast<TaskManager*>(req->user_ctx);
        if (task_mgr == nullptr) return ESP_FAIL;

        const int fd = httpd_req_to_sockfd(req);
        task_mgr->getTelemetry().setWebSocketClientFd(fd);
        ESP_LOGI(serverConstants::TAG, "Telemetry WebSocket connected (fd=%d)", fd);
        return ESP_OK;
    }

    esp_err_t websocket_frame_handler(httpd_req_t* req) {
        auto* task_mgr = static_cast<TaskManager*>(req->user_ctx);
        if (task_mgr == nullptr) return ESP_FAIL;

        httpd_ws_frame_t ws_pkt = {};
        if (httpd_ws_recv_frame(req, &ws_pkt, 0) != ESP_OK) {
            task_mgr->getTelemetry().setWebSocketClientFd(-1);
            return ESP_FAIL;
        }

        std::array<uint8_t, 128> rx_buf{};
        if (ws_pkt.len > 0) {
            if (ws_pkt.len >= rx_buf.size()) {
                return ESP_FAIL;
            }
            ws_pkt.payload = rx_buf.data();
            if (httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len) != ESP_OK) {
                task_mgr->getTelemetry().setWebSocketClientFd(-1);
                return ESP_FAIL;
            }
        }

        // 4. Handle clean browser disconnect
        if (ws_pkt.type == HTTPD_WS_TYPE_CLOSE) {
            task_mgr->getTelemetry().setWebSocketClientFd(-1);
        }

        return ESP_OK; // Always return ESP_OK on all paths!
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

        controller->setVelocityCommand(linear_velocity, angular_velocity);

        return httpd_resp_send(
            req,
            "saved",
            HTTPD_RESP_USE_STRLEN
        );
    }

}