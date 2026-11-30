#pragma once

#include "esp_http_server.h"

class TaskManager;

httpd_handle_t start_webserver(TaskManager* task_manager);
