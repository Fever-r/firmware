#pragma once
#include <sys/socket.h>

int  rtsp_pump_start(void);
void rtsp_pump_stop(void);
void handle_client(int client_fd, struct sockaddr_storage *client_addr, socklen_t addr_len);
void spawn_client_thread(int client_fd, struct sockaddr_storage *client_addr, socklen_t addr_len);
