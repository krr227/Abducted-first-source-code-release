#include "net_shared.h"
#include <stdio.h>
#include <mmsystem.h>

bool net_init_winsock(void){
    WSADATA wsa;
    return WSAStartup(MAKEWORD(2,2), &wsa) == 0;
}

void net_shutdown_winsock(void){
    WSACleanup();
}

int net_set_nonblocking(SOCKET s){
    u_long nb = 1;
    return ioctlsocket(s, FIONBIO, &nb);
}

int net_send_all(SOCKET s, const void* data, int len){
    const char* p = (const char*)data;
    int sent_total = 0;
    while(sent_total < len){
        int sent = send(s, p + sent_total, len - sent_total, 0);
        if(sent <= 0) return 0;
        sent_total += sent;
    }
    return 1;
}

int net_recv_all(SOCKET s, void* data, int len){
    char* p = (char*)data;
    int got_total = 0;
    while(got_total < len){
        int got = recv(s, p + got_total, len - got_total, 0);
        if(got <= 0) return 0;
        got_total += got;
    }
    return 1;
}

void net_addr_to_string(const struct sockaddr_in* addr, char* out, int out_sz){
    if(!out || out_sz <= 0){
        return;
    }
    out[0] = 0;
    if(!addr) return;
    char ip[64] = {0};
    inet_ntop(AF_INET, &addr->sin_addr, ip, (DWORD)sizeof(ip));
    _snprintf(out, out_sz, "%s:%u", ip[0] ? ip : "0.0.0.0", (unsigned)ntohs(addr->sin_port));
    out[out_sz - 1] = 0;
}

uint32_t net_time_ms(void){
    return (uint32_t)timeGetTime();
}
