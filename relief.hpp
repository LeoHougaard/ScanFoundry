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
        float bend=0,repeatDepth=0,repeatWeight=0,repeatMatch=0;
        cv::Vec2f check{};
    };
    // Fit h = plane + curvature * (r^2 - fitted_r^2). The residualized
    // radial term cannot move a constant or a slope. Its two moments also
    // let the opposite group score a proposed fit without revisiting hits.
    struct Radial {
        Sums radius;
        float rr=0,rz=0;
        void add(float x,float y,float r,float h,float w){
            radius.add(x,y,r,w);rr+=w*r*r;rz+=w*r*h;
        }
        bool model(P plane,P& trend,float& curvature)const{
            if(!radius.predict(trend,.0008f,1.8f)||trend[2]<=.0005f)return false;
            P r(radius.xz,radius.yz,radius.z);
            float var=rr-trend.dot(r);
            if(var<=.00001f*radius.n)return false;
            float bound=.08f/trend[2];
            curvature=clamp((rz-plane.dot(r))/var,-bound,bound);
            return true;
        }
        // Score an estimate fitted on OTHER frames, at the measured
        // coordinates in this fold. The minimum of the weighted prediction
        // error along the proposed change is numerator / denominator.
        cv::Vec2f score(const Sums& h,P plane,P trend,float curvature)const{
            P r(radius.xz,radius.yz,radius.z);
            cv::Matx33f gram(h.xx,h.xy,h.x,h.xy,h.yy,h.y,h.x,h.y,h.n);
            P cross=r-gram*trend;
            float numerator=rz-trend.dot(P(h.xz,h.yz,h.z))-plane.dot(cross);
            float denom=rr-trend.dot(r+cross);
            if(denom<=0)return {};
            return cv::Vec2f(curvature*numerator,curvature*curvature*denom)*(1.f/h.n);
        }
    };
    struct Row {
        float x,y,z,dx,dy,w;
        int frame;
    };
    struct FrameMass {float broad=0,narrow=0;P rays{};};
    vector<FrameMass> frames;
    vector<Row> hits;
    // Re-estimate depth from repeated returns after the ordinary fit.
    // Split on the tangent direction with more angular spread. Each side
    // must independently surround the query, with several distinct frames.
    // This avoids treating successive rows of one bright stripe as votes.
    void consensus(const RangeFit& range,P plane,float fine,Offset& out){
        float sum=0;cv::Vec2f first{},second{};
        for(auto& h:hits){
            auto& m=frames[h.frame];
            m.narrow=0;
            if(!range.tracked[h.frame])continue;
            float w=h.w*window(h.x*h.x+h.y*h.y,fine)/(1.f+.12f*m.broad);
            sum+=w;
            first+=w*cv::Vec2f(h.dx,h.dy);
            m.rays+=w*P(h.dx,h.dy,1.f);
            second+=w*cv::Vec2f(h.dx*h.dx,h.dy*h.dy);
        }
        if(sum<1)return;
        first*=1.f/sum;
        second=second*(1.f/sum)-first.mul(first);
        int axis=second[1]>second[0];
        if(second[axis]<.0064f)return;
        Sums side[2];
        float squares[2]{},angle[2]{};
        // All rows from a given frame stay together even near the split.
        for(auto& h:hits){
            if(!range.tracked[h.frame])continue;
            auto& m=frames[h.frame];
            float dir=axis?h.dy:h.dx;
            int g=m.rays[axis]>first[axis]*m.rays[2];
            float w=h.w*window(h.x*h.x+h.y*h.y,fine)/(1.f+.12f*m.broad);
            if(w<=0)continue;
            // Soft rejection, in mm. Compare at each hit's actual position
            // so the slope of the patch is not counted as range noise.
            float e=h.z-plane[0]*h.x-plane[1]*h.y-plane[2];
            // Downweight gross outliers, keep the inlier response almost flat.
            w/=max(1.f,abs(e)/.125f);
            side[g].add(h.x,h.y,h.z,w);
            squares[g]+=w*(w+2*m.narrow);m.narrow+=w;
            angle[g]+=w*dir;
        }
        P a,b;
        if(!side[0].predict(a,.0008f,.95f)||!side[1].predict(b,.0008f,.95f))return;
        float count[2];
        for(int j=0;j<2;j++){
            count[j]=side[j].n*side[j].n/max(1.e-9f,squares[j]);
            angle[j]/=side[j].n;
        }
        float weaker=min(count[0],count[1]);
        float delta=a[2]-b[2];
        float agreement=1.f/(1.f+delta*delta*625.f);
        float gain=fade((weaker-3.f)/(weaker+2.f))*fade((angle[1]-angle[0]-.10f)/.19f)*agreement;
        if(gain<.02f)return;
        // Sublinear evidence prevents one heavily repeated view taking over.
        float left=sqrtf(count[0]),right=sqrtf(count[1]);
        out.repeatDepth=(a[2]*left+b[2]*right)/(left+right);
        out.repeatWeight=gain;
        // Credit detail only when the two independent directions depart
        // from the broad fit together. A large count alone is insufficient.
        float da=a[2]-out.broad,db=b[2]-out.broad;
        out.repeatMatch=2.f*da*db/(da*da+db*db+.00045f);
    }
    bool useRepeats=false;
    float sigma;
    explicit LocalRelief(int views,double feature=0):frames(views),
        sigma(feature>0?clamp(.30f*float(feature),.10f,.28f):.15f){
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
        const float wide=precision(.42f),fine=precision(sigma),middle=sqrtf(wide*fine);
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

        Sums base,mid,close,half[2],small[2];
        Radial combined,split[2];
        float zz=0,frameSquares=0;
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
            combined.add(a,b,r,h.z,inner);split[g].add(a,b,r,h.z,inner);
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
        float a=clamp(l[2]-left[2],-.14f,.14f),b=clamp(r[2]-right[2],-.14f,.14f);
        float mass=confidence*support;
        agreement={0,2.f*mass*a*b,mass*(a*a+b*b+.00005f)};
        out={broad[2],clamp(med[2]-broad[2],-.09f,.09f),
             narrow[2]-broad[2],confidence,support};
        P trend;float k;
        if(support>0&&combined.model(narrow,trend,k)){
            out.bend=-trend[2]*k;
            P ltrend,rtrend;float kl,kr;
            if(min(small[0].count(),small[1].count())>=8&&independent>=10&&
               split[0].model(l,ltrend,kl)&&split[1].model(r,rtrend,kr)){
                auto x=split[1].score(small[1],l,ltrend,kl);
                auto y=split[0].score(small[0],r,rtrend,kr);
                out.check=(x+y)*(.5f*mass);
            }
        }
        if(useRepeats)consensus(range,narrow,fine,out);
        return true;
    }
};
}
