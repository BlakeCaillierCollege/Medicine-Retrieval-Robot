#include "server.hpp"
#include "handlers.hpp"
#include <array>
#include <cstdint>
#include "esp_log.h"
#include "MotorController.hpp"
#include "TaskManager.hpp"
#include "page_assets.hpp"



httpd_handle_t startControlServer(TaskManager* task_mgr) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 10;
    httpd_handle_t server = nullptr;
    // boots up the server with the default configuration
    esp_err_t result = httpd_start(&server, &config);
    if (result != ESP_OK) {
        ESP_LOGE(serverConstants::TAG, "Failed to start HTTP server: %s", esp_err_to_name(result));
        return nullptr;
    }

    // =============================================
    // adds the root handler
    httpd_uri_t root = {};
    root.uri = "/";
    root.method = HTTP_GET;
    root.handler = handlers::control_page_get_handler;
    result = httpd_register_uri_handler(server, &root);
    if (result != ESP_OK) {
        ESP_LOGE(serverConstants::TAG, "Failed to register root page: %s", esp_err_to_name(result));
        httpd_stop(server);
        return nullptr;
    }

    // this is the handler for the functions of the buttons
    httpd_uri_t page_js = {};
    page_js.uri = "/page.js";
    page_js.method = HTTP_GET;
    page_js.handler = handlers::page_js_get_handler;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &page_js));

    // this is the handler for the look of the page (other than text)
    httpd_uri_t page_css = {};
    page_css.uri = "/page.css";
    page_css.method = HTTP_GET;
    page_css.handler = handlers::page_css_get_handler;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &page_css));
    // =============================================

    // ============================================
    // Telemetry uris
    httpd_uri_t telemetry_select = {};
    telemetry_select.uri = "/telemetry/select";
    telemetry_select.method = HTTP_POST;
    telemetry_select.handler = handlers::telemetry_select_handler;
    telemetry_select.user_ctx = task_mgr;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &telemetry_select));
    httpd_uri_t telemetry_start = {};
    telemetry_start.uri = "/telemetry/start";
    telemetry_start.method = HTTP_POST;
    telemetry_start.handler = handlers::telemetry_start_handler;
    telemetry_start.user_ctx = task_mgr;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &telemetry_start));
    httpd_uri_t telemetry_stop = {};
    telemetry_stop.uri = "/telemetry/stop";
    telemetry_stop.method = HTTP_POST;
    telemetry_stop.handler = handlers::telemetry_stop_handler;
    telemetry_stop.user_ctx = task_mgr;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &telemetry_stop));
    httpd_uri_t telemetry_get = {};
    telemetry_get.uri = "/telemetry/get";
    telemetry_get.method = HTTP_GET;
    telemetry_get.handler = handlers::telemetry_get_handler;
    telemetry_get.user_ctx = task_mgr;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &telemetry_get));

    // =============================================
    // WebSocket telemetry for web page
    task_mgr->getTelemetry().setWebSocketServer(server);
    httpd_uri_t web_telemetry = {};
    web_telemetry.uri          = "/telemetry";
    web_telemetry.method       = HTTP_GET;
    web_telemetry.handler      = handlers::websocket_frame_handler;
    web_telemetry.ws_post_handshake_cb = handlers::websocket_client_connected;
    web_telemetry.user_ctx     = task_mgr;
    web_telemetry.is_websocket = true;
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &web_telemetry));

    // =============================================
    // controlling from web server
    httpd_uri_t command_velocity = {};
    command_velocity.uri = "/command/velocity";
    command_velocity.method = HTTP_POST;
    command_velocity.handler = handlers::velocity_command_handler;
    command_velocity.user_ctx = &task_mgr->getController(); // Pass the MotorController instance to the handler
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &command_velocity));
    // =============================================
    ESP_LOGI(serverConstants::TAG, "HTTP server listening on port %d", config.server_port);
    return server;
}
