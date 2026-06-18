/**
 * @file cobs.h
 * @brief Consistent Overhead Byte Stuffing (COBS) framing codec.
 *
 * COBS encodes an arbitrary byte buffer so the result contains no 0x00 bytes,
 * letting a single 0x00 act as an unambiguous packet delimiter on a byte stream.
 * Worst-case overhead is one byte per 254 input bytes. Shared between the RP2350
 * firmware and host-side tools to frame bulk-endpoint packets (see
 * usb_can_protocol.h); the Linux kernel module carries its own equivalent.
 *
 * @author Leo Walker
 * @copyright (c) Leo Walker 2025 @ MIT License @cite MIT License
 */

#ifndef _COBS_H_
#define _COBS_H_

#include <stdint.h>
#include <stddef.h>

/**
 * @brief Maximum encoded size for a given decoded length (excludes the delimiter).
 * Callers that also append the 0x00 delimiter need one more byte.
 */
#define COBS_ENCODE_MAX(len) ((len) + ((len) / 254) + 1)

/**
 * @brief COBS-encodes a buffer. The output never contains a 0x00 byte.
 *
 * @param src Source buffer to encode.
 * @param len Number of bytes in src.
 * @param dst Destination buffer; must hold at least COBS_ENCODE_MAX(len) bytes.
 *            The caller appends the 0x00 frame delimiter after the returned length.
 * @return Number of bytes written to dst (not including any delimiter).
 */
size_t cobs_encode(const uint8_t *src, size_t len, uint8_t *dst);

/**
 * @brief COBS-decodes a buffer (the 0x00 delimiter must already be stripped).
 *
 * @param src Encoded bytes, with no trailing 0x00 delimiter.
 * @param len Number of bytes in src.
 * @param dst Destination buffer; must hold at least len bytes.
 * @return Number of decoded bytes written to dst, or 0 if src is malformed
 *         (contains an embedded zero or is truncated).
 */
size_t cobs_decode(const uint8_t *src, size_t len, uint8_t *dst);

#endif /* _COBS_H_ */
