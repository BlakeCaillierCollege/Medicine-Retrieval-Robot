#pragma once

#include "esp_http_server.h"

class TaskManager;

httpd_handle_t startControlServer(TaskManager* task_manager);
