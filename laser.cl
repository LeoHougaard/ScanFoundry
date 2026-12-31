// SPDX-License-Identifier: AGPL-3.0-or-later
// Two rectified images stacked vertically. Calculate subpixel ridge centers.
kernel void ridges(global const uchar *gray, global float *center, int threshold) {
    int i=get_global_id(0), x=i%1280;
    center[i]=0;
    if(x<7 || x>=1273 || gray[i]<threshold || gray[i]<=gray[i-1] || gray[i]<gray[i+1]) return;
    float base=max(19.f, .5f*(gray[i-6]+gray[i+6]));
    if(gray[i]-base<12 || max(gray[i-6],gray[i+6])>gray[i]*.72f) return;
    float sum=0, moment=0;
    for(int j=-5;j<=5;j++){
        float w=max(0.f,gray[i+j]-base);
        sum+=w;
        moment+=w*j;
    }
    if(sum>32 && fabs(moment)<1.6f*sum) center[i]=x+moment/sum;
}
