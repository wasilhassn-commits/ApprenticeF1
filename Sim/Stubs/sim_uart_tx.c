#include "uart_tx.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdbool.h>
#include <sys/socket.h>
#include <unistd.h>

#define SIM_UART_TX_PORT 9873U

static int                s_sock = -1;
static struct sockaddr_in s_dest;
static bool               s_init_attempted = false;

static void ensure_socket(void) {
    if (s_init_attempted) return;
    s_init_attempted = true;

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return;

    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        (void)fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }

    s_dest = (struct sockaddr_in){
        .sin_family = AF_INET,
        .sin_port   = htons(SIM_UART_TX_PORT),
    };
    if (inet_pton(AF_INET, "127.0.0.1", &s_dest.sin_addr) != 1) {
        close(fd);
        return;
    }

    s_sock = fd;
}

void UART_SendBytes(UART_HandleTypeDef* huart, const uint8_t* data, uint16_t len) {
    (void)huart;
    if (!data || len == 0U) return;

    ensure_socket();
    if (s_sock < 0) return;

    (void)sendto(s_sock, data, (size_t)len, 0,
                 (const struct sockaddr*)&s_dest, sizeof(s_dest));
}