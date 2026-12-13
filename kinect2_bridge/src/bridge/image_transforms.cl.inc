// SPDX-License-Identifier: Apache-2.0
// Embedded at compile time so the installed driver is independent of its source tree.
R"CLC(
inline uint3 pixel(global const uchar4 *src, int x, int y, int w, int h, int rgbx)
{
  if(x < 0 || x >= w || y < 0 || y >= h)
    return (uint3)(0);
  uchar4 p = src[y*w + w-1-x];
  return convert_uint3(rgbx ? p.zyx : p.xyz);
}

// The CV_16SC2 maps store the top-left source pixel. CV_16UC1 packs
// floor(frac_y * 32) and floor(frac_x * 32) in the low ten bits.
kernel void color_view(global const uchar4 *src, int w, int h, int rgbx,
                       int mode, global const short2 *xy, global const ushort *fractions,
                       global uchar *bgr, global uchar *mono)
{
  int x = get_global_id(0), y = get_global_id(1);
  int index = y * get_global_size(0) + x;
  uint3 p;
  if(mode == 4) // sensor-native output bypasses the legacy horizontal reflection
    p = pixel(src,w-1-x,y,w,h,rgbx);
  else if(mode == 0)
    p = pixel(src,x,y,w,h,rgbx);
  else if(mode == 1)
  {
    int u = 2*x, v = 2*y;
    p = (pixel(src,u,v,w,h,rgbx) + pixel(src,u+1,v,w,h,rgbx) +
         pixel(src,u,v+1,w,h,rgbx) + pixel(src,u+1,v+1,w,h,rgbx) + 2u) >> 2;
  }
  else
  {
    int2 uv = convert_int2(xy[index]);
    int u = uv.x, v = uv.y;
    uint f = fractions[index], ax = f & 31u, ay = (f >> 5) & 31u;
    p = (pixel(src,u,v,w,h,rgbx) * ((32u-ax)*(32u-ay)) +
         pixel(src,u+1,v,w,h,rgbx) * (ax*(32u-ay)) +
         pixel(src,u,v+1,w,h,rgbx) * ((32u-ax)*ay) +
         pixel(src,u+1,v+1,w,h,rgbx) * (ax*ay) + 512u) >> 10;
  }
  if(bgr) vstore3(convert_uchar3(p), index, bgr);
  // OpenCV COLOR_BGR2GRAY's 15-bit BT.601 coefficients.
  if(mono) mono[index] = (p.x*3735u + p.y*19235u + p.z*9798u + 16384u) >> 15;
}

inline uint sample16(global const float *src, int x, int y, int w, int h)
{
  if(x < 0 || x >= w || y < 0 || y >= h)
    return 0;
  float v = src[y*w + w-1-x];
  return isfinite(v) ? convert_ushort_sat_rte(v) : 0;
}

kernel void scalar_view(global const float *src, int depth,
                        global const short2 *xy, global const ushort *fractions,
                        global const short2 *nearest, global ushort *raw, global ushort *rect,
                        global const uchar *palette, global uchar *raw_bgr, global uchar *rect_bgr)
{
  int w = get_global_size(0), h = get_global_size(1);
  int x = get_global_id(0), y = get_global_id(1), index = y*w+x;
  if(raw || raw_bgr)
  {
    uint value = sample16(src,x,y,w,h);
    if(raw) raw[index] = value;
    if(raw_bgr) vstore3(vload3(value, palette), index, raw_bgr);
  }
  if(!rect && !rect_bgr) return;
  int2 uv = convert_int2(xy[index]);
  int u = uv.x, v = uv.y;
  uint f = fractions[index], ax = f & 31u, ay = (f >> 5) & 31u;
  if(depth)
  {
    int2 n = convert_int2(nearest[index]);
    uint value = sample16(src,n.x,n.y,w,h);
    if(rect) rect[index] = value;
    if(rect_bgr) vstore3(vload3(value, palette), index, rect_bgr);
  }
  else
  {
    uint sum = sample16(src,u,v,w,h)*((32u-ax)*(32u-ay)) +
               sample16(src,u+1,v,w,h)*(ax*(32u-ay)) +
               sample16(src,u,v+1,w,h)*((32u-ax)*ay) +
               sample16(src,u+1,v+1,w,h)*(ax*ay);
    rect[index] = convert_ushort_sat_rte((float)sum * (1.0f / 1024.0f));
  }
}
)CLC"
