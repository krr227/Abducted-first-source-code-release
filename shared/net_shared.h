#pragma once
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <stdint.h>
#include <stdbool.h>

bool net_init_winsock(void);
void net_shutdown_winsock(void);
int  net_set_nonblocking(SOCKET s);
int  net_send_all(SOCKET s, const void* data, int len);
int  net_recv_all(SOCKET s, void* data, int len);
void net_addr_to_string(const struct sockaddr_in* addr, char* out, int out_sz);
uint32_t net_time_ms(void);
