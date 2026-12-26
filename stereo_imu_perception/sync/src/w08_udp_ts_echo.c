#define _POSIX_C_SOURCE 200809L

#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

/*
 * Lightweight read-only UDP CLOCK_MONOTONIC echo responder for W08 cross-clock fitting.
 * Packet layout (24 bytes, little-endian on both x86_64 and ARMv7):
 *   offset 0:  uint32_t magic      (0x57303843 = "W08C")
 *   offset 4:  uint32_t generation (echoed back)
 *   offset 8:  uint64_t seq        (echoed back)
 *   offset 16: uint64_t board_mono_ns (filled on board via CLOCK_MONOTONIC)
 */
#define W08_MAGIC 0x57303843U

static volatile sig_atomic_t g_stop = 0;

static void handle_sig(int sig) {
    (void)sig;
    g_stop = 1;
}

static uint64_t mono_now_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0ULL;
    }
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

int main(int argc, char** argv) {
    int port = 9208;
    int max_seconds = 180;
    uint32_t gen = 1U;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            port = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--max-seconds") == 0 && i + 1 < argc) {
            max_seconds = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--generation") == 0 && i + 1 < argc) {
            gen = (uint32_t)strtoul(argv[++i], NULL, 10);
        } else {
            fprintf(stderr, "Usage: %s [--port N] [--max-seconds N] [--generation N]\n", argv[0]);
            return 2;
        }
    }
    if (port <= 0 || port > 65535 || max_seconds <= 0) {
        fprintf(stderr, "Invalid arguments.\n");
        return 2;
    }

    signal(SIGINT, handle_sig);
    signal(SIGTERM, handle_sig);

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        perror("socket");
        return 1;
    }

    int reuse = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons((uint16_t)port);

    if (bind(fd, (struct sockaddr*)&addr, sizeof(addr)) != 0) {
        perror("bind");
        close(fd);
        return 1;
    }

    uint64_t deadline_ns = mono_now_ns() + (uint64_t)max_seconds * 1000000000ULL;
    uint64_t served = 0;

    fprintf(stdout, "READY port=%d gen=%u max_s=%d\n", port, gen, max_seconds);
    fflush(stdout);

    while (!g_stop) {
        uint64_t now = mono_now_ns();
        if (now >= deadline_ns) {
            break;
        }
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(fd, &rfds);
        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = 200000;

        int rc = select(fd + 1, &rfds, NULL, NULL, &tv);
        if (rc < 0) {
            if (errno == EINTR) continue;
            perror("select");
            break;
        }
        if (rc == 0 || !FD_ISSET(fd, &rfds)) {
            continue;
        }

        uint8_t buf[24];
        struct sockaddr_in peer;
        socklen_t peer_len = sizeof(peer);
        ssize_t n = recvfrom(fd, buf, sizeof(buf), 0, (struct sockaddr*)&peer, &peer_len);
        uint64_t rx_ns = mono_now_ns();
        if (n != (ssize_t)sizeof(buf)) {
            continue;
        }
        uint32_t magic = 0;
        memcpy(&magic, buf, sizeof(magic));
        if (magic != W08_MAGIC) {
            continue;
        }
        memcpy(buf + 4, &gen, sizeof(gen));
        memcpy(buf + 16, &rx_ns, sizeof(rx_ns));
        (void)sendto(fd, buf, sizeof(buf), 0, (struct sockaddr*)&peer, peer_len);
        ++served;
    }

    close(fd);
    fprintf(stdout, "EXIT served=%llu\n", (unsigned long long)served);
    fflush(stdout);
    return 0;
}
