/**
 * @file cobs.c
 * @brief Consistent Overhead Byte Stuffing (COBS) framing codec.
 *
 * @author Leo Walker
 * @copyright (c) Leo Walker 2025 @ MIT License @cite MIT License
 */

#include "cobs.h"

size_t cobs_encode(const uint8_t *src, size_t len, uint8_t *dst)
{
    size_t read_idx = 0;
    size_t write_idx = 1;  // dst[0] is reserved for the first code byte.
    size_t code_idx = 0;   // Position of the code byte for the current run.
    uint8_t code = 1;      // Distance to the next zero (or end of run), 1-255.

    while (read_idx < len)
    {
        if (src[read_idx] == 0)
        {
            // End the current run at this zero; the code encodes its length.
            dst[code_idx] = code;
            code = 1;
            code_idx = write_idx++;
            read_idx++;
        }
        else
        {
            dst[write_idx++] = src[read_idx++];
            code++;
            if (code == 0xFF)
            {
                // Maximum run length reached; emit the code and start a new run.
                dst[code_idx] = code;
                code = 1;
                code_idx = write_idx++;
            }
        }
    }

    dst[code_idx] = code;
    return write_idx;
}

size_t cobs_decode(const uint8_t *src, size_t len, uint8_t *dst)
{
    size_t read_idx = 0;
    size_t write_idx = 0;

    while (read_idx < len)
    {
        uint8_t code = src[read_idx];
        if (code == 0)
            return 0;  // A zero may only appear as the (already stripped) delimiter.

        read_idx++;
        for (uint8_t i = 1; i < code; i++)
        {
            if (read_idx >= len)
                return 0;  // Truncated run.
            dst[write_idx++] = src[read_idx++];
        }

        // A run shorter than 0xFF stood in for a zero, unless we are at the end.
        if (code != 0xFF && read_idx < len)
            dst[write_idx++] = 0;
    }

    return write_idx;
}
