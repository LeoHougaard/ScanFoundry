// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "coverage.hpp"

// Disposable display offsets, indexed like the live coverage map. Neither
// the recorded returns nor the evidence used for blue dots goes through here.
// The two groups vote on whether an offset from the surrounding surface
// repeats. A coherent bump or engraving should remain visible.
struct LiveSurface {
    struct Site {
        P first{},offset{};
        int count=0;
        bool enough(const Coverage::Cell& c)const{
            return c.blue()&&count>=2&&c.frames-count>=2;
        }
        P second(const Coverage::Cell& c)const{
            return c.mean+(c.mean-first)*(float(count)/(c.frames-count));
        }
    };
    vector<Site> sites;
    unsigned frame=0;
    size_t cursor=0;
    static constexpr int maxFits=384;
    static constexpr float limit=.055f;
    double seconds=0;
    int updates=0;

    P fit(const Coverage& map,int id)const{
        const auto& c=map.cells[id];const Site& s=sites[id];
        V center{},a{},b{};
        M cov=M::zeros();
        int count=0;
        // The center is deliberately left out of the local reference.
        for(int i=-1;i<=1;i++)for(int j=-1;j<=1;j++)for(int k=-1;k<=1;k++){
            if(!i&&!j&&!k)continue;
            auto it=map.index.find(Coverage::key(V(c.mean)+V(i,j,k)*Coverage::spacing));
            if(it==map.index.end()||it->second==id)continue;
            int ix=it->second;
            auto& other=map.cells[ix];auto& sample=sites[ix];
            if(!sample.enough(other))continue;
            V d=V(other.mean)-V(c.mean);
            if(d.dot(d)>1.25)continue;
            center+=d;cov+=d*d.t();
            a+=V(sample.first-s.first);b+=V(sample.second(other)-s.second(c));
            count++;
        }
        if(count<6)return {};
        double inv=1./count;
        center*=inv;
        V values;M axes;
        if(!cv::eigen(cov*inv-center*center.t(),values,axes))return {};
        // Reject poorly constrained strips, creases, mixed depths and
        // one-sided neighborhoods at boundaries.
        if(values[1]<.055||values[2]>.0049||center.dot(center)>.075)return {};
        V normal(axes(2,0),axes(2,1),axes(2,2));
        double da=normal.dot(a)*inv,db=normal.dot(b)*inv,d=normal.dot(center);
        if(abs(d)>.16||max(abs(da),abs(db))>.22)return {};
        double repeat=clamp(2*da*db/(da*da+db*db+.0001),0.,1.);
        double flat=clamp((.0049-values[2])/.0035,0.,1.);
        return P(normal)*clamp(float(.78*flat*(1-repeat)*d),-limit,limit);
    }
    void add(Coverage& map,const Frame& f){
        double start=nowSec();
        if(!sites.capacity())sites.reserve(Coverage::capacity);
        bool first=(++frame*2654435761u)>>31;
        map.add(f,[&](int id,P x){
            if(id>=int(sites.size()))sites.resize(id+1);
            auto& s=sites[id];
            if(first)s.first+=(x-s.first)*(1.f/++s.count);
            if(!s.enough(map.cells[id]))s.offset={};
        });
        // Rotate across the current frame when saturated. No scan-sized
        // refits, queue or waiting for a worker on the acquisition path.
        size_t n=map.touched.size();
        int fits=0;
        for(size_t i=0;i<n;i++){
            int id=map.touched[(cursor+i)%n];
            auto& s=sites[id];
            if(!s.enough(map.cells[id]))continue;
            s.offset=fit(map,id);
            ++fits;
            if(fits>=maxFits||(!(fits%32)&&nowSec()-start>.0015)){
                cursor+=i+1;break;
            }
        }
        updates+=fits;seconds+=nowSec()-start;
    }
};
