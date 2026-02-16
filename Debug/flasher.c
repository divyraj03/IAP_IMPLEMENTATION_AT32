/*
 * server_send_bin.c
 * -----------------
 * Simple PC-side sender for .bin file over serial to AT32 bootloader
 * Uses raw termios, 115200 8N1, no flow control
 *
 * Compile:
 *     gcc -o sendbin server_send_bin.c
 *
 * Usage:
 *     ./sendbin /dev/ttyUSB0 firmware.bin
 *     ./sendbin /dev/ttyACM0 build/myapp.bin
 *
 * Protocol:
 *   1. Send uint32_t file size (little endian)
 *   2. Send exactly that many bytes (raw binary)
 *   3. Send uint16_t checksum (sum of all bytes % 65536, LE)
 *   4. Wait for 1-byte response: 'K'=OK, 'E'=error
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <errno.h>
#include <sys/stat.h>

#define BAUDRATE    B115200
#define TIMEOUT_SEC  5      // receive timeout

static int open_serial(const char *port) {
    int fd = open(port, O_RDWR | O_NOCTTY | O_SYNC);
    if (fd < 0) {
        perror("open");
        return -1;
    }

    struct termios tty;
    memset(&tty, 0, sizeof(tty));

    if (tcgetattr(fd, &tty) != 0) {
        perror("tcgetattr");
        close(fd);
        return -1;
    }

    cfsetospeed(&tty, BAUDRATE);
    cfsetispeed(&tty, BAUDRATE);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;     // 8 bits
    tty.c_cflag &= ~PARENB;                         // no parity
    tty.c_cflag &= ~CSTOPB;                         // 1 stop bit
    tty.c_cflag &= ~CRTSCTS;                        // no HW flow control
    tty.c_cflag |= CLOCAL | CREAD;                  // ignore modem, enable reading

    tty.c_iflag &= ~(IXON | IXOFF | IXANY);         // no SW flow control
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);

    tty.c_oflag &= ~OPOST;                          // raw output
    tty.c_oflag &= ~(ONLCR | OCRNL);

    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG); // raw input

    // Minimal timeout (non-blocking read behavior)
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = TIMEOUT_SEC * 10;             // tenths of second

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        perror("tcsetattr");
        close(fd);
        return -1;
    }

    tcflush(fd, TCIOFLUSH);
    return fd;
}

static uint16_t compute_checksum(const uint8_t *data, size_t len) {
    uint32_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return (uint16_t)(sum & 0xFFFF);
}

int main(int argc, char *argv[]) {
    if (argc != 3) {
        fprintf(stderr, "Usage: %s <serial_port> <bin_file>\n", argv[0]);
        fprintf(stderr, "Example: %s /dev/ttyUSB0 firmware.bin\n", argv[0]);
        return 1;
    }

    const char *port = argv[1];
    const char *filename = argv[2];

    // Open binary file
    FILE *fp = fopen(filename, "rb");
    if (!fp) {
        perror("fopen");
        return 1;
    }

    // Get file size
    struct stat st;
    if (fstat(fileno(fp), &st) != 0) {
        perror("fstat");
        fclose(fp);
        return 1;
    }
    size_t file_size = st.st_size;

    if (file_size == 0 || file_size > 1024*1024) {  // arbitrary max 1MB
        fprintf(stderr, "File size invalid: %zu bytes\n", file_size);
        fclose(fp);
        return 1;
    }

    // Read entire file into memory (simple & fast for firmware)
    uint8_t *buffer = malloc(file_size);
    if (!buffer) {
        perror("malloc");
        fclose(fp);
        return 1;
    }

    if (fread(buffer, 1, file_size, fp) != file_size) {
        perror("fread");
        free(buffer);
        fclose(fp);
        return 1;
    }
    fclose(fp);

    // Compute simple checksum
    uint16_t checksum = compute_checksum(buffer, file_size);

    // Open serial port
    int fd = open_serial(port);
    if (fd < 0) {
        free(buffer);
        return 1;
    }

    printf("Sending %s (%zu bytes) to %s at 115200 8N1...\n", filename, file_size, port);

    // 1. Send file size (4 bytes, little-endian)
    uint32_t size_le = (uint32_t)file_size;
    if (write(fd, &size_le, 4) != 4) {
        perror("write size");
        goto cleanup;
    }

    // Small delay - give target time to prepare
    usleep(50000);

    // 2. Send binary data
    ssize_t written = write(fd, buffer, file_size);
    if ((size_t)written != file_size) {
        perror("write data");
        goto cleanup;
    }

    // 3. Send checksum (2 bytes, little-endian)
    uint16_t cs_le = checksum;
    if (write(fd, &cs_le, 2) != 2) {
        perror("write checksum");
        goto cleanup;
    }

    printf("File sent. Waiting for ACK...\n");

    // 4. Wait for 1-byte response
    uint8_t response = 0;
    ssize_t n = read(fd, &response, 1);

    if (n == 1) {
        if (response == 'K') {
            printf("Success: Target ACK = 'K' (OK)\n");
        } else if (response == 'E') {
            fprintf(stderr, "Error: Target reported failure ('E')\n");
        } else {
            fprintf(stderr, "Unexpected response: 0x%02X\n", response);
        }
    } else if (n == 0) {
        fprintf(stderr, "Timeout waiting for ACK\n");
    } else {
        perror("read ACK");
    }

cleanup:
    tcflush(fd, TCIOFLUSH);
    close(fd);
    free(buffer);
    return (n == 1 && response == 'K') ? 0 : 1;
}
