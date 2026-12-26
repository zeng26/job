#include <cuda_runtime.h>
#include <math.h>
#include <stdint.h>

/*
 * Fused letterbox + bilinear resize + BGR->RGB + normalize(1/255) + HWC->CHW kernel.
 * Matches OpenCV cv2.resize(..., INTER_LINEAR) half-pixel center mapping:
 *   sx = (dx + 0.5f) * (src_w / nw) - 0.5f
 *   sy = (dy + 0.5f) * (src_h / nh) - 0.5f
 */
__global__ void letterbox_bgr_to_nchw_f32_kernel(
    const uint8_t* __restrict__ src_bgr,
    int src_w,
    int src_h,
    int src_step,
    float* __restrict__ dst_nchw,
    int dst_size,
    int nw,
    int nh,
    int pad_x,
    int pad_y,
    float pad_val_norm)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= dst_size || y >= dst_size) return;

    int plane = dst_size * dst_size;
    int out_idx = y * dst_size + x;

    int dx = x - pad_x;
    int dy = y - pad_y;
    if (dx < 0 || dx >= nw || dy < 0 || dy >= nh) {
        dst_nchw[out_idx]             = pad_val_norm;
        dst_nchw[plane + out_idx]     = pad_val_norm;
        dst_nchw[2 * plane + out_idx] = pad_val_norm;
        return;
    }

    float scale_x = static_cast<float>(src_w) / static_cast<float>(nw);
    float scale_y = static_cast<float>(src_h) / static_cast<float>(nh);
    float sx = (static_cast<float>(dx) + 0.5f) * scale_x - 0.5f;
    float sy = (static_cast<float>(dy) + 0.5f) * scale_y - 0.5f;

    if (sx < 0.0f) sx = 0.0f;
    if (sy < 0.0f) sy = 0.0f;
    float max_x = static_cast<float>(src_w - 1);
    float max_y = static_cast<float>(src_h - 1);
    if (sx > max_x) sx = max_x;
    if (sy > max_y) sy = max_y;

    int x0 = static_cast<int>(floorf(sx));
    int y0 = static_cast<int>(floorf(sy));
    int x1 = (x0 + 1 < src_w) ? (x0 + 1) : x0;
    int y1 = (y0 + 1 < src_h) ? (y0 + 1) : y0;
    float fx = sx - static_cast<float>(x0);
    float fy = sy - static_cast<float>(y0);

    float w00 = (1.0f - fx) * (1.0f - fy);
    float w01 = fx * (1.0f - fy);
    float w10 = (1.0f - fx) * fy;
    float w11 = fx * fy;

    const uint8_t* p00 = src_bgr + y0 * src_step + x0 * 3;
    const uint8_t* p01 = src_bgr + y0 * src_step + x1 * 3;
    const uint8_t* p10 = src_bgr + y1 * src_step + x0 * 3;
    const uint8_t* p11 = src_bgr + y1 * src_step + x1 * 3;

    // Input BGR -> Output RGB normalized to [0, 1]
    float b = w00 * p00[0] + w01 * p01[0] + w10 * p10[0] + w11 * p11[0];
    float g = w00 * p00[1] + w01 * p01[1] + w10 * p10[1] + w11 * p11[1];
    float r = w00 * p00[2] + w01 * p01[2] + w10 * p10[2] + w11 * p11[2];

    const float inv255 = 1.0f / 255.0f;
    dst_nchw[out_idx]             = r * inv255;
    dst_nchw[plane + out_idx]     = g * inv255;
    dst_nchw[2 * plane + out_idx] = b * inv255;
}

extern "C" int w15_letterbox_bgr_to_nchw_f32(
    const uint8_t* d_src_bgr,
    int src_w,
    int src_h,
    int src_step,
    float* d_dst_nchw,
    int dst_size,
    int pad_val,
    void* cuda_stream)
{
    if (!d_src_bgr || !d_dst_nchw || src_w <= 0 || src_h <= 0 || dst_size <= 0 || src_step < src_w * 3) {
        return -1;
    }

    float scale_w = static_cast<float>(dst_size) / static_cast<float>(src_w);
    float scale_h = static_cast<float>(dst_size) / static_cast<float>(src_h);
    float scale = (scale_w < scale_h) ? scale_w : scale_h;
    int nw = static_cast<int>(lrintf(static_cast<float>(src_w) * scale));
    int nh = static_cast<int>(lrintf(static_cast<float>(src_h) * scale));
    if (nw < 1) nw = 1;
    if (nh < 1) nh = 1;
    if (nw > dst_size) nw = dst_size;
    if (nh > dst_size) nh = dst_size;
    int pad_x = (dst_size - nw) / 2;
    int pad_y = (dst_size - nh) / 2;

    dim3 block(16, 16);
    dim3 grid((dst_size + block.x - 1) / block.x,
              (dst_size + block.y - 1) / block.y);
    cudaStream_t stream = reinterpret_cast<cudaStream_t>(cuda_stream);

    letterbox_bgr_to_nchw_f32_kernel<<<grid, block, 0, stream>>>(
        d_src_bgr, src_w, src_h, src_step, d_dst_nchw,
        dst_size, nw, nh, pad_x, pad_y,
        static_cast<float>(pad_val) / 255.0f);

    cudaError_t err = cudaGetLastError();
    return (err == cudaSuccess) ? 0 : static_cast<int>(err);
}
