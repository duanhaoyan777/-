#ifndef DRIVE_FRAME_H
#define DRIVE_FRAME_H
#include <stdint.h>

enum { FRAME_SYNC, FRAME_TYPE, FRAME_SEQUENCE, FRAME_FORWARD, FRAME_STRAFE,
       FRAME_TURN, FRAME_KEYS, FRAME_SHOULDER, FRAME_CRC, FRAME_SIZE };
enum { DRIVE_SYNC = 0xA5, DRIVE_LEGACY_TYPE = 0xD1, DRIVE_TYPE = 0xD2,
       DRIVE_LEGACY_SIZE = 8, AXIS_ZERO = 100 };

enum {
    KEY_UP = 1u << 0, KEY_DOWN = 1u << 1, KEY_LEFT = 1u << 2,
    KEY_RIGHT = 1u << 3, KEY_W = 1u << 4, KEY_A = 1u << 5,
    KEY_S = 1u << 6, KEY_D = 1u << 7,
    ARM_MOTION_KEYS = KEY_LEFT | KEY_RIGHT | KEY_W | KEY_A | KEY_S | KEY_D
};

static inline unsigned Drive_FrameSize(uint8_t type)
{
    if (type == DRIVE_TYPE) return FRAME_SIZE;
    if (type == DRIVE_LEGACY_TYPE) return DRIVE_LEGACY_SIZE;
    return 0;
}

/* Axes are 0..200, centered at 100. CRC-8/ATM excludes the trailing CRC byte. */
static inline uint8_t Drive_Crc(const uint8_t *frame, unsigned length)
{
    uint8_t crc = 0;
    for (unsigned i = 0; i + 1 < length; ++i) {
        crc ^= frame[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0x07u : 0u));
        }
    }
    return crc;
}
#endif
