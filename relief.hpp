// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "range_fit.hpp"

namespace optical {
// A broad fit rejects range noise, but can average across both edges of a
// narrow stroke. Compare two apertures at the same query, in disjoint
// groups of camera frames. A small aperture earns weight only where both
// groups see the same change. No target part, dimensions or shapes enter
// the estimates. All distances here are in mm.
struct LocalRelief {
    using Sums=RangeFit::Sums;
    struct Offset {
        float broad=0,middle=0,narrow=0,weight=0,support=0;
    };
    struct Row {
        float x,y,z,dx,dy,w;
        int frame;
    };
    struct FrameMass {float broad=0,narrow=0;};
    vector<FrameMass> frames;
    vector<Row> hits;
    explicit LocalRelief(int views):frames(views){
        if(views)hits.reserve(512);
    }
    static float fade(float q){return clamp(q,0.f,1.f);}
    static float window(float r2,float inverse){
        float q=max(0.f,1.f-inverse*r2);q*=q;return q*q;
    }
    static float precision(float sigma){return 1.f/(10.f*sigma*sigma);}

    bool estimate(const RangeFit& range,P p,P normal,Offset& out,P& agreement){
        constexpr float radius=.90f;
        if(range.views<24||range.width<radius)return false;
        for(int j=0;j<3;j++)if(p[j]<range.lo[j]||p[j]>range.hi[j])return false;
        for(auto& h:hits)frames[h.frame]={};
        hits.clear();
        P u=normal.cross(abs(normal[1])<.85f?P(0,1,0):P(1,0,0));
        u*=1.f/sqrtf(u.dot(u));
        const P v=normal.cross(u);
        const int id=range.index(p);
        RangeFit::Reach bounds(p-range.lo,range.width);
        Sums pilot;
        const float wide=precision(.42f),fine=precision(.15f),middle=sqrtf(wide*fine);
        int viewpoints=0;
        float stable=0;
        P direction{};
        // Use the measured locations across each stripe. A single nearest
        // row per frame would jump between rows as the query moves. Bound
        // the work in highly concentrated or repeated captures.
        for(int z=-1;z<=1;z++)for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++){
            if(bounds.distance(x,y,z)>radius*radius)continue;
            int k=id+x+range.nx*(y+range.ny*z);
            int begin=range.start[k],end=range.start[k+1],stride=1+(end-begin)/2048;
            for(int j=begin+k%stride;j<end;j+=stride){
                auto& b=range.beams[j];
                P d=b.p-p;
                if(d.dot(d)>radius*radius)continue;
                float cosine=-b.d.dot(normal),h=d.dot(normal);
                if(cosine<.33f||abs(h)>.42f)continue;
                float a=d.dot(u),t=d.dot(v);
                float w=b.weight*(range.tracked[b.frame]?1.f:.35f)/(.45f+cosine*cosine);
                float q=w*window(a*a+t*t,wide);
                if(q<.001f)continue;
                auto& mass=frames[b.frame].broad;
                if(!mass&&range.tracked[b.frame])viewpoints++;
                mass+=q;stable+=q*range.tracked[b.frame];direction+=q*b.d;
                pilot.add(a,t,h,q);
                hits.push_back({a,t,h,b.d.dot(u)/cosine,b.d.dot(v)/cosine,w,b.frame});
                if(hits.size()>=4096)return false;
            }
        }
        P fit;
        if(viewpoints<18||stable<.55f*pilot.n||pilot.count()<60.f||!pilot.predict(fit))return false;
        float diversity=1.f-direction.dot(direction)/(pilot.n*pilot.n);
        if(diversity<.008f)return false;

        Sums base,mid,close,half[2],small[2],radial;
        float zz=0,rr=0,rz=0,frameSquares=0;
        for(auto& h:hits){
            float e=h.z-fit[2]-fit[0]*h.x-fit[1]*h.y;
            // Split uncertainty between the stereo ray and registration.
            // Only the former moves a sample sideways with a range error.
            float along=.45f*e/max(.65f,1.f+.6f*(h.dx*fit[0]+h.dy*fit[1]));
            float a=h.x+h.dx*along,b=h.y+h.dy*along,r=a*a+b*b;
            auto& mass=frames[h.frame];
            float w=h.w/((1.f+14.f*e*e)*(1.f+.12f*mass.broad));
            float outer=w*window(r,wide);
            int g=(unsigned(h.frame)*2654435761u)>>31;
            base.add(a,b,h.z,outer);half[g].add(a,b,h.z,outer);
            zz+=outer*h.z*h.z;
            mid.add(a,b,h.z,w*window(r,middle));
            float inner=w*window(r,fine);
            if(inner==0)continue;
            close.add(a,b,h.z,inner);small[g].add(a,b,h.z,inner);
            radial.add(a,b,r,inner);rr+=inner*r*r;rz+=inner*r*h.z;
            // Effective support is computed by frame, including all the
            // cross terms for correlated samples on the same stripe.
            frameSquares+=inner*(inner+2*mass.narrow);mass.narrow+=inner;
        }
        P broad,med,narrow,left,right,l,r;
        if(!base.predict(broad)||!mid.predict(med)||!close.predict(narrow)||
           !half[0].predict(left)||!half[1].predict(right)||
           !small[0].predict(l,.0008f,1.8f)||!small[1].predict(r,.0008f,1.8f))return false;
        float variance=max(0.f,(zz-broad[0]*base.xz-broad[1]*base.yz-broad[2]*base.z)/base.n);
        float confidence=range.strength*fade((base.count()-60.f)/95.f)*fade((diversity-.008f)/.04f)*
            fade((.034f-variance)/.018f)*fade((.085f-abs(left[2]-right[2]))/.047f)*
            fade((.19f-abs(broad[2]))/.075f);
        if(confidence<.1f||broad[0]*broad[0]+broad[1]*broad[1]>.48f)return false;
        float independent=close.n*close.n/max(1.e-9f,frameSquares);
        float support=fade((min(small[0].count(),small[1].count())-1.5f)/3.f)*
            fade((independent-4.f)/8.f)*fade((.17f-abs(l[2]-r[2]))/.10f)*
            fade((.60f-narrow[0]*narrow[0]-narrow[1]*narrow[1])/.27f);
        // Correct finite aperture bias using the observed radial moment,
        // only for a well-conditioned, independently supported estimate.
        float bend=0;P moments;
        if(support>0&&radial.predict(moments)){
            float cov=rz-narrow[0]*radial.xz-narrow[1]*radial.yz-narrow[2]*radial.z;
            float var=rr-moments[0]*radial.xz-moments[1]*radial.yz-moments[2]*radial.z;
            if(var>.00001f*radial.n)bend=clamp(-moments[2]*cov/var,-.08f,.08f);
        }
        float a=clamp(l[2]-left[2],-.14f,.14f),b=clamp(r[2]-right[2],-.14f,.14f);
        float mass=confidence*support;
        agreement={0,2.f*mass*a*b,mass*(a*a+b*b+.00005f)};
        out={broad[2],clamp(med[2]-broad[2],-.09f,.09f),
             clamp(narrow[2]+.55f*bend-broad[2],-.112f,.112f),confidence,support};
        return true;
    }
};
}
