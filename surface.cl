// SPDX-License-Identifier: AGPL-3.0-or-later
// Positive distance faces the camera. Accumulate a compact, ray-oriented
// signed distance kernel around each sparse laser hit, in grid units.
kernel void integrate(global const float4 *samples, global const float4 *poses,
                      global int *field, int4 dims, float4 base,
                      global const uchar *roi, int4 coarse) {
    float4 p = samples[get_global_id(0)];
    int i = (int)p.w * 3;
    p.w = 1;
    float4 a = poses[i], b = poses[i+1], c = poses[i+2];
    float3 hit = (float3)(dot(a,p), dot(b,p), dot(c,p));
    // New native builds pass the signed grid index of the first sample.
    // Older executables and the offline reference pass a metric origin.
#ifdef INSPIRE_PLATE_GRID
#ifdef SF_PACKED_VOLUME
    if (!get_global_id(0)) field[2*coarse.w] += coarse.z;
#endif
    int3 start = convert_int3(base.xyz);
    float3 g = hit * base.w;
    // A ray whose center falls just beyond a slab can still contribute
    // to its first or last two sample layers.
    if (!all(isfinite(g)) || p.z <= 0 || any(g.xy < base.xy+1) ||
        any(g.xy >= base.xy+convert_float2(dims.xy)-2) ||
        g.z < base.z-2 || g.z >= base.z+dims.z+1) return;
#else
    int3 start = (int3)(0);
    float3 delta = hit - base.xyz;
    float3 g = delta * base.w;
    if (!all(isfinite(g)) || p.z <= 0 || any(g < 1) || any(g >= convert_float3(dims.xyz)-2)) return;
    // One mask cell per mm. A one-cell empty guard at the grid edge.
    int3 q = convert_int3_rtz(delta);
    if (coarse.x>0 && !roi[q.x + coarse.x * (q.y + coarse.y*q.z)]) return;
#endif
    float3 view = normalize((float3)(a.w,b.w,c.w) - hit);
    int3 lo = convert_int3_rtn(g) - start - 1;
    for (int z=max(0,lo.z); z<min(dims.z,lo.z+4); ++z)
    for (int y=lo.y; y<lo.y+4; ++y)
    for (int x=lo.x; x<lo.x+4; ++x) {
        float3 r = convert_float3((int3)(x,y,z) + start) - g;
        float k = 1.f - dot(r,r)*0.25f;
        if (k <= 0) continue;
        int w = convert_int_rte(64.f*k*k);
        if (!w) continue;
        int offset = 2*(x + dims.x*(y + z*dims.y));
        atomic_add(field + offset, convert_int_rte(64.f*w*dot(view,r)));
        atomic_add(field + offset + 1, w);
    }
}

kernel void resolve(global const int2 *field, global float *volume, int threshold) {
    int i = get_global_id(0);
    int2 v = field[i];
#ifdef SF_PACKED_VOLUME
    // The last word carries a submission ID through clear, fusion, resolve
    // and readback. It is outside all geometry and never enters the mesh.
    if(i==get_global_size(0)-1){ volume[i]=(float)v.x; return; }
#endif
    volume[i] = v.y >= threshold ? (float)v.x / (64.f*v.y) : 4.f;
}

// Each occupied surface cell contributes at most one local tangent plane.
#ifdef SF_PACKED_VOLUME
kernel void splat_regions(global const float4 *samples,global const float4 *normals,
                  global int *field,global const int4 *regions,float scale,float radius,
                  int count,int submission) {
    int i=get_global_id(0);
    if(!i)field[2*count]+=submission;
    float4 p=samples[i],normal=normals[i];
    int region=2*(int)normal.w;
    int4 dims=regions[region];
    if(!dims.x)return;
    int3 start=regions[region+1].xyz;
    float3 g=p.xyz*scale,n=normal.xyz;
    field+=2*dims.w;
#else
kernel void splat(global const float4 *samples,global const float4 *normals,
                  global int *field,int4 dims,float4 base,float radius) {
    int i=get_global_id(0);
    float4 p=samples[i];
    float3 n=normals[i].xyz;
#ifdef INSPIRE_PLATE_GRID
    int3 start=convert_int3(base.xyz);
    float3 g=p.xyz*base.w;
#else
    int3 start=(int3)(0);
    float3 g=(p.xyz-base.xyz)*base.w;
#endif
#endif
    int3 lo=max((int3)(0),convert_int3_rtn(g-radius)-start);
    int3 hi=min(dims.xyz-1,convert_int3_rtp(g+radius)-start);
    if(any(lo>hi))return;
    for(int z=lo.z;z<=hi.z;z++)for(int y=lo.y;y<=hi.y;y++)for(int x=lo.x;x<=hi.x;x++){
        float3 delta=convert_float3((int3)(x,y,z)+start)-g;
        float k=1-dot(delta,delta)/(radius*radius);
        if(k<=0)continue;
        int w=convert_int_rte(64*p.w*k*k);
        if(!w)continue;
        int j=2*(x+dims.x*(y+dims.y*z));
        atomic_add(field+j,convert_int_rte(64*w*clamp(dot(delta,n),-2.8f,2.8f)));
        atomic_add(field+j+1,w);
    }
}
