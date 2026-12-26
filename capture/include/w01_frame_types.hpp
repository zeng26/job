#ifndef STEREO_IMU_PERCEPTION_W01_FRAME_TYPES_HPP
#define STEREO_IMU_PERCEPTION_W01_FRAME_TYPES_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <linux/videodev2.h>

namespace sip {

// Drop / anomaly classification written into frames.csv `drop_reason`.
// Empty string in CSV means clean frame (no detected issue at capture/queue stage).
enum class DropReason : uint8_t {
    NONE = 0,
    V4L2_ERROR_FLAG = 1,
    BYTES_OVERFLOW = 2,
    BAD_JPEG_SOI = 3,
    BAD_JPEG_EOI = 4,
    BAD_YUYV_SIZE = 5,
    QUEUE_DROP_OLDEST = 6,
    PAYLOAD_POOL_TOO_SMALL = 7,
    SHUTDOWN_UNCONSUMED = 8
};

inline const char* drop_reason_str(DropReason r) {
    switch (r) {
        case DropReason::NONE: return "";
        case DropReason::V4L2_ERROR_FLAG: return "v4l2_error_flag";
        case DropReason::BYTES_OVERFLOW: return "bytes_overflow";
        case DropReason::BAD_JPEG_SOI: return "bad_jpeg_soi";
        case DropReason::BAD_JPEG_EOI: return "bad_jpeg_eoi";
        case DropReason::BAD_YUYV_SIZE: return "bad_yuyv_size";
        case DropReason::QUEUE_DROP_OLDEST: return "queue_drop_oldest";
        case DropReason::PAYLOAD_POOL_TOO_SMALL: return "payload_pool_too_small";
        case DropReason::SHUTDOWN_UNCONSUMED: return "shutdown_unconsumed";
    }
    return "unknown";
}

inline std::string fourcc_to_string(uint32_t fmt) {
    char s[5];
    s[0] = static_cast<char>(fmt & 0xFFU);
    s[1] = static_cast<char>((fmt >> 8) & 0xFFU);
    s[2] = static_cast<char>((fmt >> 16) & 0xFFU);
    s[3] = static_cast<char>((fmt >> 24) & 0xFFU);
    s[4] = '\0';
    return std::string(s);
}

inline const char* clock_id_from_v4l2_flags(uint32_t flags) {
#ifdef V4L2_BUF_FLAG_TIMESTAMP_MASK
    uint32_t ts_type = flags & V4L2_BUF_FLAG_TIMESTAMP_MASK;
    if (ts_type == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC) return "monotonic";
#ifdef V4L2_BUF_FLAG_TIMESTAMP_COPY
    if (ts_type == V4L2_BUF_FLAG_TIMESTAMP_COPY) return "copy";
#endif
    return "unknown";
#else
    (void)flags;
    return "unknown";
#endif
}

inline const char* stamp_kind_from_v4l2_flags(uint32_t flags) {
#ifdef V4L2_BUF_FLAG_TSTAMP_SRC_MASK
    uint32_t src = flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK;
    if (src == V4L2_BUF_FLAG_TSTAMP_SRC_SOE) return "driver_soe";
    if (src == V4L2_BUF_FLAG_TSTAMP_SRC_EOF) return "driver_eof";
    return "driver_unknown";
#else
    (void)flags;
    return "driver_unknown";
#endif
}

// IEEE 802.3 CRC32 for .mjpgpack payload integrity verification.
inline uint32_t crc32_ieee(const uint8_t* data, size_t len) {
    static uint32_t table[256];
    static bool initialized = false;
    if (!initialized) {
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k) {
                if (c & 1U) {
                    c = 0xEDB88320U ^ (c >> 1);
                } else {
                    c >>= 1;
                }
            }
            table[i] = c;
        }
        initialized = true;
    }
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc = table[(crc ^ data[i]) & 0xFFU] ^ (crc >> 8);
    }
    return crc ^ 0xFFFFFFFFU;
}

// Little-endian serialization helpers (no struct packing assumptions).
inline void put_u32_le(uint8_t* dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFU);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFU);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFU);
}

inline void put_u64_le(uint8_t* dst, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        dst[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFU);
    }
}

// Pack file format:
//   File header (24 bytes):
//     [0..7]   "MJPGPK01"
//     [8..11]  version = 1 (u32 LE)
//     [12..15] width (u32 LE)
//     [16..19] height (u32 LE)
//     [20..23] pixelformat fourcc (u32 LE)
//   Each frame record:
//     [0..3]   "FRM1"
//     [4..7]   generation (u32 LE)
//     [8..11]  sequence (u32 LE)
//     [12..15] v4l2_flags (u32 LE)
//     [16..19] bytes_used (u32 LE)
//     [20..23] buf_length (u32 LE)
//     [24..31] dq_ns (u64 LE)
//     [32..35] payload_crc32 (u32 LE)
//     [36..39] reserved (u32 LE, currently marker_ok)
//     [40..]   payload (bytes_used bytes)
static const size_t kPackFileHeaderBytes = 24;
static const size_t kPackRecHeaderBytes = 40;

inline void encode_pack_file_header(uint8_t out[kPackFileHeaderBytes],
                                    uint32_t width, uint32_t height, uint32_t pixfmt) {
    std::memcpy(out, "MJPGPK01", 8);
    put_u32_le(out + 8, 1U);
    put_u32_le(out + 12, width);
    put_u32_le(out + 16, height);
    put_u32_le(out + 20, pixfmt);
}

inline void encode_pack_rec_header(uint8_t out[kPackRecHeaderBytes],
                                   uint32_t generation,
                                   uint32_t sequence,
                                   uint32_t v4l2_flags,
                                   uint32_t bytes_used,
                                   uint32_t buf_length,
                                   uint64_t dq_ns,
                                   uint32_t payload_crc32,
                                   uint32_t marker_ok) {
    std::memcpy(out, "FRM1", 4);
    put_u32_le(out + 4, generation);
    put_u32_le(out + 8, sequence);
    put_u32_le(out + 12, v4l2_flags);
    put_u32_le(out + 16, bytes_used);
    put_u32_le(out + 20, buf_length);
    put_u64_le(out + 24, dq_ns);
    put_u32_le(out + 32, payload_crc32);
    put_u32_le(out + 36, marker_ok);
}

// Fixed-size POD telemetry row queued from capture/consumer thread to async CSV writer.
struct FrameRecord {
    uint32_t generation;
    uint32_t sequence;
    uint32_t buf_index;
    uint32_t buf_length;
    uint32_t bytes_used;
    uint32_t v4l2_flags;
    uint32_t seq_delta;
    uint32_t queue_depth;
    uint64_t driver_ns;
    uint64_t dq_ns;
    uint64_t publish_ns;
    uint32_t consumer_delay_ms;
    uint8_t seq_reset;
    uint8_t marker_ok;
    uint8_t drop_reason;
    uint8_t reserved;
};

} // namespace sip

#endif // STEREO_IMU_PERCEPTION_W01_FRAME_TYPES_HPP
