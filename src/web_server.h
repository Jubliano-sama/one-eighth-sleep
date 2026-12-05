#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <Arduino.h>

// Initialize web server
void web_server_loop();
void web_server_init(void);

// Start the server (call after WiFi is connected)
void web_server_start(void);

// Stop the server
void web_server_stop(void);

// Check if server is running
bool web_server_is_running(void);

#endif // WEB_SERVER_H
