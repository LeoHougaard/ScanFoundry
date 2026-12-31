// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"
#if defined(__AVX2__)
#include <immintrin.h>
#endif

namespace stripe {
// Extra observations for machined metal. Use the rectified grayscale images
// directly. Detect the low-contrast ridge independently in each eye and
// require a unique stereo pair before considering its local continuity.
struct Faint {
    static constexpr int W=1280;
    static_assert(W%16==0);
    static constexpr float threshold=1.45f;
    // [1 4 6 4 1] in each direction without an 8-bit rounding step. Each
    // output lies in [0,65280]. Each camera is handled separately.
    static void profile(const cv::Mat& image,int y,unsigned short* dst){
        alignas(32) unsigned short tmp[W];
#if defined(__AVX2__)
        auto plus=[](__m256i a,__m256i b){return _mm256_add_epi16(a,b);};
        auto binomial=[&](__m256i a,__m256i b,__m256i c,__m256i d,__m256i e){
            auto x=plus(plus(a,e),_mm256_slli_epi16(c,1));
            return plus(x,_mm256_slli_epi16(plus(plus(b,d),c),2));
        };
        for(int i=0;i<W;i+=16){
            auto get=[&](int k){
                return _mm256_cvtepu8_epi16(_mm_loadu_si128((const __m128i*)(image.ptr<unsigned char>(y+k)+i)));
            };
            _mm256_store_si256((__m256i*)(tmp+i),binomial(get(-2),get(-1),get(0),get(1),get(2)));
        }
        for(int i=2;i+18<=W;i+=16){
            auto get=[&](int k){return _mm256_loadu_si256((const __m256i*)(tmp+i+k));};
            _mm256_storeu_si256((__m256i*)(dst+i),binomial(get(-2),get(-1),get(0),get(1),get(2)));
        }
        constexpr int tail=2+16*((W-4)/16);
#else
        for(int x=0;x<W;x++){
            auto p=[&](int i){return int(image.ptr<unsigned char>(y+i)[x]);};
            tmp[x]=p(-2)+4*p(-1)+6*p(0)+4*p(1)+p(2);
        }
        constexpr int tail=2;
#endif
        dst[1]=tmp[1]+4*tmp[0]+6*tmp[1]+4*tmp[2]+tmp[3];
        for(int x=tail;x<W-2;x++)
            dst[x]=tmp[x-2]+4*tmp[x-1]+6*tmp[x]+4*tmp[x+1]+tmp[x+2];
        dst[W-2]=tmp[W-4]+4*tmp[W-3]+6*tmp[W-2]+4*tmp[W-1]+tmp[W-2];
    }

    static int peaks(const cv::Mat& image,int imgY,float* pos,float* signal){
        int count=0;
        alignas(32) unsigned short p[W];
        profile(image,imgY,p);
        constexpr unsigned short cutoff=static_cast<unsigned short>((16.f+threshold)*256.f)+1;
        for(int chunk=8;chunk<W-8&&count<64;chunk+=16){
#if defined(__AVX2__)
            auto get=[&](int d){return _mm256_loadu_si256((const __m256i*)(p+chunk+d));};
            __m256i a=get(0),b=get(-1),c=get(+1);
            auto ge=[&](__m256i u,__m256i v){return _mm256_cmpeq_epi16(_mm256_max_epu16(u,v),u);};
            auto valid=_mm256_andnot_si256(ge(b,a),ge(a,_mm256_max_epu16(c,_mm256_set1_epi16(cutoff))));
            if(_mm256_testz_si256(valid,valid))continue;
#endif
            for(int x=chunk;x<chunk+16&&count<64;x++){
                if(p[x]<cutoff||p[x]<=p[x-1]||p[x]<p[x+1])continue;
                float a=p[x]/256.f;
                float b0=(p[x-6]+p[x-7])/512.f,b1=(p[x+6]+p[x+7])/512.f;
                float base=max(16.f,.5f*(b0+b1));
                float power=a-base;
                if(power<threshold||a-max(b0,b1)<threshold*.63f)continue;
                float weight=0,xsum=0;
                for(int k=-5;k<=5;k++){
                    float w=max(0.f,p[x+k]/256.f-base);
                    weight+=w*w;xsum+=w*w*k;
                }
                if(weight<power*power*1.65f||abs(xsum)>1.6f*weight)continue;
                pos[count]=x+xsum/weight;signal[count]=power;count++;
            }
        }
        return count;
    }

    struct Hit {float l,r;int y;float sl,sr;};
    // Estimate a local 2D line in each image from actual neighboring
    // detections. Require evidence on both sides, a small fit residual
    // and similar contrast in both eyes. Never interpolate a missing row.
    static bool refine(const vector<Hit>& line,int j,float& l,float& r){
        const auto& h=line[j];
        if(min(h.sl,h.sr)>12||max(h.sl,h.sr)>min(h.sl,h.sr)*4.f)return false;
        float sum=1,sy=0,syy=0,xx=0;
        cv::Vec2f total{},slope{};
        int count[2]={};
        for(int dir:{-1,1}){
            int last=j;
            for(int k=j+dir;k>=0&&k<int(line.size());k+=dir){
                auto& q=line[k];int dy=q.y-h.y;
                if(abs(dy)>6)break;
                auto& prev=line[last];
                int step=abs(q.y-prev.y);
                if(!step||step>2)break;
                if(abs(q.l-prev.l)>1.4f*step||abs(q.r-prev.r)>1.4f*step||
                   abs((q.l-q.r)-(prev.l-prev.r))>1.55f*step)break;
                cv::Vec2f d(q.l-h.l,q.r-h.r);
                float w=1.f/(1.f+.07f*dy*dy);
                xx+=d.dot(d)*w;sum+=w;sy+=dy*w;syy+=dy*dy*w;
                total+=d*w;slope+=d*(dy*w);
                count[dir>0]++;last=k;
            }
        }
        if(min(count[0],count[1])==0||count[0]+count[1]<6)return false;
        float det=sum*syy-sy*sy;
        cv::Vec2f delta=(total*syy-slope*sy)*(1.f/det);
        if(abs(delta[0]-delta[1])>.75||delta.dot(delta)>.6)return false;
        cv::Vec2f g=(slope*sum-total*sy)*(1.f/det);
        if((xx-delta.dot(total)-g.dot(slope))/sum>.12)return false;
        l=h.l+delta[0];r=h.r+delta[1];return true;
    }
};
} // namespace stripe
