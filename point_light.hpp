// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "point_spacing.hpp"

// Fixed object-space normals give the dots shape under rotation. The grid
// is only for lighting. Never smooth, move or fill in the measured dots.
struct PointLight {
    Cloud normals;
    struct Bin {P mean{};int count=0;};
    void build(const Cloud& points,double spacing){
        normals.clear();
        if(points.size()<8)return;
        const float cell=float(max(.55,spacing*1.6));
        const float inv=1.f/cell;
        unordered_map<uint64_t,int> bins;
        bins.reserve(min<size_t>(points.size(),100000));
        vector<Bin> sites;
        vector<int> ids;ids.reserve(points.size());
        auto key=[](P p){
            return SpacedCloud::key(cvFloor(p[0]),cvFloor(p[1]),cvFloor(p[2]));
        };
        for(auto p:points){
            auto entry=bins.emplace(key(p*inv),int(sites.size()));
            if(entry.second)sites.emplace_back();
            int id=entry.first->second;
            sites[id].mean+=p;sites[id].count++;ids.push_back(id);
            // An unusually sparse, very large overview still has depth
            // shading. Keep the extra display cost bounded.
            if(sites.size()>180000)return;
        }
        for(auto& s:sites)s.mean*=1.f/s.count;
        Cloud local(sites.size());
        const auto& table=bins;
        cv::parallel_for_(cv::Range(0,int(sites.size())),[&](cv::Range r){
            for(int i=r.start;i<r.end;i++){
                auto p=sites[i].mean,grid=p*inv;
                int a=cvFloor(grid[0]),b=cvFloor(grid[1]),c=cvFloor(grid[2]);
                V center{};M cov=M::zeros();double sum=0;
                for(int z=c-2;z<=c+2;z++)for(int y=b-2;y<=b+2;y++)for(int x=a-2;x<=a+2;x++){
                    auto it=table.find(SpacedCloud::key(x,y,z));
                    if(it==table.end())continue;
                    V d=V((sites[it->second].mean-p)*inv);
                    double w=1-d.dot(d)/5.76;
                    if(w<=0)continue;
                    center+=d*w;cov+=(d*d.t())*w;sum+=w;
                }
                if(sum<3)continue;
                center*=1./sum;cov=cov*(1./sum)-center*center.t();
                V eigen;M axes;
                if(!cv::eigen(cov,eigen,axes)||eigen[1]<.08||eigen[2]>.48*eigen[1])continue;
                local[i]=P(axes(2,0),axes(2,1),axes(2,2));
            }
        });
        normals.reserve(ids.size());
        for(int id:ids)normals.push_back(local[id]);
    }
    cv::Vec4b shade(size_t i,const M& rotation,float z,const cv::Vec4b* hue)const{
        float light=.62f;
        if(i<normals.size()&&normals[i].dot(normals[i])>.5f){
            V n=rotation*V(normals[i]);if(n[2]>0)n=-n;
            light=float(.10+.73*max(0.,n.dot(V(-.43,-.55,-.71)))+.17*abs(n[2]));
        }
        if(hue){
            // Keep confirmed blue and tentative gold recognizable.
            float f=.76f+.24f*light;
            return {uchar((*hue)[0]*f),uchar((*hue)[1]*f),uchar((*hue)[2]*f),255};
        }
        int l=clamp(int(82+164*light-clamp(z*.95f,-23.f,32.f)),66,255);
        return cv::Vec4b(l,l*93/100,l*75/100,255);
    }
    // Choose an initial inspection angle once per scan. Orient the long
    // dimension across the screen and prefer the better observed side.
    // A live view and the user's own orbit never follow this heuristic.
    M home(const Coverage& map,const vector<int>& ids,const vector<uchar>* mask)const{
        if(!map.plate||map.blue<120||normals.size()!=ids.size())return M::eye();
        const auto z=map.normal;
        auto include=[&](size_t i){return (!mask||(*mask)[i])&&map.cells[ids[i]].blue();};
        M cov=M::zeros();V mean{};double count=0,height2=0;
        for(size_t i=0;i<ids.size();i++){
            if(!include(i))continue;
            V p=V(map.cells[ids[i]].mean)-map.origin;
            double h=p.dot(z);p-=z*h;
            cov+=p*p.t();mean+=p;height2+=h*h;count++;
        }
        if(count<120)return M::eye();
        cov-=mean*mean.t()*(1./count);
        V values;M basis;
        if(!cv::eigen(cov,values,basis)||values[0]<count)return M::eye();
        V x(basis(0,0),basis(0,1),basis(0,2)),y=cv::normalize(z.cross(x));
        if(length(y)<.99)return M::eye();
        double slope=height2<.20*values[0]?1.2:.59;
        double best=-1;M view=M::eye();
        for(double side:{-1.,1.})for(double end:{-1.,1.}){
            V eye=cv::normalize(x*(end*.44)+y*(side*.90)+z*slope);
            double score=0;
            for(size_t i=0;i<ids.size();i++){
                if(!include(i))continue;
                V n(normals[i]);
                double dot=n.dot(V(map.cells[ids[i]].firstRay));
                if(abs(dot)<.10)continue;
                if(dot<0)n=-n;
                score+=max(0.,eye.dot(n));
            }
            if(score<=best)continue;
            best=score;
            V right=cv::normalize(z.cross(eye)),down=right.cross(eye);
            view=M(right[0],right[1],right[2],down[0],down[1],down[2],-eye[0],-eye[1],-eye[2]);
        }
        return best>=20?view:M::eye();
    }
};
