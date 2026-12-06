// SPDX-License-Identifier: Apache-2.0
R"CLC(
#pragma OPENCL FP_CONTRACT OFF

typedef struct { int source; int row; float x; } Projection;

kernel void clear_nearest(global uint *nearest)
{
  nearest[get_global_id(0)] = as_uint(INFINITY);
}

kernel void project(global const Projection *map, global const float *depth,
                    float shift, float fx, float rounded_center,
                    global int *offsets, global uint *nearest)
{
  int i = get_global_id(0);
  Projection p = map[i];
  int offset = -1;
  if(p.source >= 0)
  {
    float z = depth[p.source];
    if(isfinite(z) && z > 0)
    {
      // Use libfreenect2's linear color index and round-towards-zero.
      float rx = (p.x + shift / z) * fx + rounded_center;
      long j = (long)p.row + convert_int_sat_rtz(rx);
      if(j >= 0 && j < 1920*1080)
      {
        offset = (int)j;
        // Positive finite float bit patterns sort in unsigned integer order.
        atomic_min(nearest + offset, as_uint(z));
      }
    }
  }
  offsets[i] = offset;
}

kernel void gather(global const Projection *map, global const float *depth,
                   global const uchar4 *rgba, global const int *offsets,
                   global const uint *nearest, global uchar4 *output)
{
  int i = get_global_id(0);
  int offset = offsets[i];
  uchar4 pixel = (uchar4)0;
  if(offset >= 0)
  {
    // Reading the symmetric 5x3 neighborhood gives the same minimum as
    // spreading each source depth across that window in the SDK filter.
    uint best = as_uint(INFINITY);
    for(int dy = -1; dy <= 1; ++dy)
      for(int dx = -2; dx <= 2; ++dx)
      {
        int j = offset + dy*1920 + dx;
        if(j >= 0 && j < 1920*1080)
          best = min(best, nearest[j]);
      }
    float z = depth[map[i].source];
    if((z - as_float(best)) / z <= 0.01f)
      pixel = rgba[offset];
  }
  output[i] = pixel;
}
)CLC"
