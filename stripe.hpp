// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"

namespace stripe {
struct Hit {
    float l,r;
    int y,leftPeak,rightPeak;
    int support=0;
    float x1=0,x2=0;
};

// Use the fast quantised blur to locate peaks, then re-evaluate a short
// profile in the original image for weak returns. Rounding the filtered
// image to 8 bits can lose a significant fraction of a dim stripe's signal.
inline float centre(const cv::Mat& image,int x,int y,float coarse){
    if(x<8||x>=image.cols-8)return coarse;
    constexpr float a=.40261995f,b=.24420134f,c=.05448868f;
    float profile[17];
    auto mid=image.ptr<uchar>(y)+x-8;
    auto up=image.ptr<uchar>(y-1)+x-8,down=image.ptr<uchar>(y+1)+x-8;
    auto top=image.ptr<uchar>(y-2)+x-8,bottom=image.ptr<uchar>(y+2)+x-8;
    for(int i=0;i<17;i++)
        profile[i]=a*mid[i]+b*(up[i]+down[i])+c*(top[i]+bottom[i]);
    auto value=[&](int j){
        int i=j+8;
        return a*profile[i]+b*(profile[i-1]+profile[i+1])+c*(profile[i-2]+profile[i+2]);
    };
    float base=max(16.f,.5f*(value(-6)+value(6)));
    float blend=clamp((18.f-(value(0)-base))/13.f,0.f,1.f);
    if(blend<=0)return coarse;
    float sum=0,offset=0;
    for(int j=-5;j<=5;j++){
        float w=max(0.f,value(j)-base);
        sum+=w*w;offset+=j*w*w;
    }
    if(sum<3.f)return coarse;
    float change=x+offset/sum-coarse;
    return abs(change)<=.75f?coarse+blend*change:coarse;
}

// Gaussian filtering mixes depths near a discontinuity. Look for a
// concentrated change between two relatively stable runs. A sloped face
// can span several pixels of disparity without containing a step.
inline bool transition(const vector<Hit>& line,int k,int minimum){
    auto& mid=line[k];
    if(k<2||k+2>=int(line.size()))return false;
    auto disparity=[](const Hit& h){return h.x1-h.x2;};
    float here=disparity(mid),lo=here,hi=here;
    for(int offset:{-2,-1,1,2}){
        auto& p=line[k+offset];
        if(p.support<minimum||p.y-mid.y!=offset||abs(p.x1-mid.x1)>6)continue;
        float d=disparity(p);lo=min(lo,d);hi=max(hi,d);
    }
    if(hi-lo<(minimum==2?1.25f:.75f))return false;
    for(int i=max(3,k-2);i<=min(k+1,int(line.size())-5);i++){
        auto& a=line[i-3];auto& b=line[i+4];
        if(a.y+7!=b.y||a.support<minimum||b.support<minimum)continue;
        if(abs(a.x1-b.x1)>8||abs(a.x2-b.x2)>8)continue;
        float left=disparity(line[i-1]),right=disparity(line[i+2]);
        float step=abs(right-left);
        if(step<(minimum==2?1.2f:.85f))continue;
        float tails=abs(disparity(a)-left)+abs(disparity(b)-right);
        if(tails>.62f*step)continue;
        if(abs(disparity(line[i])-disparity(line[i+1]))<step*.28f)continue;
        bool run=true;
        for(int j=i-2;j<=i+4;j++){
            auto& p=line[j];auto& q=line[j-1];
            if(p.y!=q.y+1||p.support<minimum||abs(p.x1-q.x1)>3.5f||abs(p.x2-q.x2)>3.5f){run=false;break;}
        }
        if(run)return true;
    }
    return false;
}
inline float singleRow(const cv::Mat& image,int x,int y,float coarse){
    auto p=image.ptr<uchar>(y)+x;
    float base=max(16.f,.25f*(p[-7]+p[-6]+p[6]+p[7]));
    float sum=0,offset=0,peak=0;
    for(int i=-5;i<=5;i++){
        float v=max(0.f,.25f*(p[i-1]+2*p[i]+p[i+1])-base);
        peak=max(peak,v);sum+=v*v;offset+=i*v*v;
    }
    if(sum<16)return coarse;
    float dx=x+offset/sum-coarse;
    return abs(dx)<1.45f?coarse+clamp(peak/11.f,.35f,1.f)*dx:coarse;
}

// On a short planar patch disparity is locally linear in image coordinates.
// Estimate the intercept on the observed row, preserving the slope. Never
// borrow from another stripe, cross a missing section or create a new row.
inline cv::Vec2f local(const vector<Hit>& line,int k,int minimum){
    auto& mid=line[k];
    float a=1,b=0,c=0;
    cv::Vec2f sum{},slope{},origin(mid.x1,mid.x2);
    int counts[2]={};
    for(int direction:{-1,1}){
        int last=k;
        for(int i=k+direction;i>=0&&i<int(line.size());i+=direction){
            auto& h=line[i];int y=h.y-mid.y;
            if(abs(y)>4)break;
            if(h.support<minimum)continue;
            auto& prev=line[last];
            int step=abs(h.y-prev.y);
            if(!step||step>2)break;
            float l=h.x1-prev.x1,r=h.x2-prev.x2;
            if(abs(l)>step*2.0f||abs(r)>step*2.0f||abs(l-r)>1.8f*step)break;
            cv::Vec2f diff(h.x1-origin[0],h.x2-origin[1]);
            float residual=(diff[0]-diff[1])*.8f;
            float t=1+residual*residual;
            float weight=1.f/((1.f+y*y*.1435f)*t*t);
            a+=weight;b+=weight*y;c+=weight*y*y;
            sum+=diff*weight;slope+=diff*(weight*y);
            counts[direction>0]++;
            last=i;
        }
    }
    float det=a*c-b*b;
    if(!counts[0]||!counts[1]||det<.35f)return origin;
    cv::Vec2f step=(sum*c-slope*b)*(1.f/det);
    if(abs(step[0]-step[1])>.65f||step.dot(step)>.32f)return origin;
    return origin+step;
}
} // namespace stripe
