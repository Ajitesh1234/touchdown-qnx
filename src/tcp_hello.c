/*
 * tcp_hello.c - minimal HTTP/JSON server for QNX 8.0
 *
 * Purpose: check that a browser or curl on the host can reach a program
 * running inside the QEMU VM, including in -icount (virtual clock) mode.
 * This is the seed of the telemetry gateway.
 *
 * Usage:  tcp_hello [port]        (default 8080)
 * Test:   curl http://localhost:8080
 *
 * Build:  qcc -Vgcc_ntox86_64 -o tcp_hello tcp_hello.c
 *
 * Educational reference, not certified for safety use.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>

int main(int argc, char **argv)
{
    int port = (argc > 1) ? atoi(argv[1]) : 8080;
    int one = 1;
    unsigned long count = 0;
    struct sockaddr_in addr;
    int srv = socket(AF_INET, SOCK_STREAM, 0);

    if (srv < 0) {
        perror("socket");
        return 1;
    }
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons((unsigned short)port);

    if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind");
        return 1;
    }
    if (listen(srv, 4) < 0) {
        perror("listen");
        return 1;
    }
    printf("tcp_hello listening on port %d\n", port);

    for (;;) {
        char req[512];
        char body[160];
        char hdr[256];
        struct timespec ts;
        int bl, hl;
        int c = accept(srv, NULL, NULL);

        if (c < 0) {
            perror("accept");
            continue;
        }
        (void)read(c, req, sizeof(req));   /* request content is ignored */
        clock_gettime(CLOCK_MONOTONIC, &ts);
        count++;

        bl = snprintf(body, sizeof(body),
                      "{\"hello\":\"QNX\",\"uptime_s\":%ld,\"requests\":%lu}\n",
                      (long)ts.tv_sec, count);
        hl = snprintf(hdr, sizeof(hdr),
                      "HTTP/1.0 200 OK\r\n"
                      "Content-Type: application/json\r\n"
                      "Access-Control-Allow-Origin: *\r\n"
                      "Content-Length: %d\r\n"
                      "Connection: close\r\n\r\n", bl);
        (void)write(c, hdr, hl);
        (void)write(c, body, bl);
        close(c);
    }
    return 0;
}
