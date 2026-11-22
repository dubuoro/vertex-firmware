// Moonraker subset on the board (issue #27, plan 12 of experiment 3). Throwaway.
#pragma once

#include <esp_http_server.h>

// Registers /websocket and a catch-all 404 with CORS headers on `server`, and starts the status pusher and the
// statistics task. Called after the other handlers, because the catch-all matches anything.
void moonrakerRegister(httpd_handle_t server);
