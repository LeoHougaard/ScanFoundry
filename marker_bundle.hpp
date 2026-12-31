// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "pass_refine.hpp"

// A second pose estimate for the offline mesh. Keep the associations
// anchored to measured targets, then alternate a robust rigid fit for each
// view and a weighted mean for each target. Do not change intrinsics, depths,
// the recorded trajectory, or the coordinate system of an additional pass.
struct MarkerBundle {
    struct Link {V from;int id;double w=1;};
    struct View {vector<Link> dots;Pose update;};
    vector<Pose> corrections;
    int moved=0;
    double bound=0;

    static bool fit(View& f,const Points& map){
        V a{},b{};double sum=0;
        for(auto& d:f.dots){a+=d.from*d.w;b+=map[d.id]*d.w;sum+=d.w;}
        if(sum<3.8)return false;
        a*=1./sum;b*=1./sum;
        M cov=M::zeros();
        for(auto& d:f.dots)cov+=((d.from-a)*(map[d.id]-b).t())*d.w;
        V sv;M u,t;
        cv::SVD::compute(cov,sv,u,t);
        if(sv[1]<40.*sum)return false; // Reject a narrow row of stickers.
        M flip=M::eye();
        if(cv::determinant(t.t()*u.t())<0)flip(2,2)=-1;
        M r=t.t()*flip*u.t();
        f.update={r,b-r*a};
        for(auto& d:f.dots){
            V delta=f.update(d.from)-map[d.id];
            d.w=1./(1.+delta.dot(delta)/(.16*.16));
        }
        return true;
    }

    static bool associate(const Capture& scan,vector<View>& views){
        auto& frames=scan.frames;
        auto& obs=scan.observations;
        if(scan.markerModel!=1||scan.table||frames.size()<24||frames.back().pass||
           scan.world.size()<6||scan.world.size()>64||obs.size()<5*frames.size())return false;
        views.resize(frames.size());
        bool timed=frames.front().seconds>=0;
        int usable=0;
        size_t cursor=0;
        double last=-1;
        // Do not replace a constrained turntable fit from an old archive.
        // That fit preserves a single camera-space plate normal for the run.
        V center=meanPt(scan.world),values;
        M moment=M::zeros(),basis;
        for(auto p:scan.world)moment+=(p-center)*(p-center).t();
        if(!cv::eigen(moment,values,basis)||values[1]<40.*scan.world.size())return false;
        V axis(basis(2,0),basis(2,1),basis(2,2));
        V firstRay=frames.front().pose.R.t()*axis;
        double travel=0;
        for(size_t i=0;i<frames.size();i++){
            const auto& frame=frames[i];
            if(frame.pass||frame.flipped||!frame.hasFit)return false;
            // With an older NPZ, use the journal only if it has exactly
            // one row group per accepted view and the associations agree.
            if(timed)while(cursor<obs.size()&&obs[cursor][0]<frame.seconds)cursor++;
            if(cursor==obs.size())return false;
            double stamp=obs[cursor][0];
            if(!isfinite(stamp)||stamp<0||stamp<=last||(timed&&frame.seconds!=stamp))return false;
            last=stamp;
            Points src;
            do{
                auto& e=obs[cursor++];
                V p(e[1],e[2],e[3]);
                if(!(p[2]>0&&p.dot(p)<1e7)||src.size()>=128)return false;
                src.push_back(p);
            }while(cursor<obs.size()&&obs[cursor][0]==stamp);
            auto matched=nearest(src,scan.world,frame.pose,.58);
            if(matched.size()<5)continue;
            travel=max(travel,length(frame.pose.R.t()*axis-firstRay));
            for(auto [a,b]:matched)views[i].dots.push_back({frame.pose(src[a]),b});
            usable++;
        }
        if((!timed&&(cursor!=obs.size()||travel<.015))||usable*5<4*int(frames.size()))return false;

        return true;
    }

    bool propose(const Capture& scan,const M& grid,V origin,V pivot,double radius){
        vector<View> views;
        if(!associate(scan,views))return false;
        Points map=scan.world;
        for(int step=0;step<8;step++){
            Points sum(map.size());vector<double> weight(map.size());
            for(auto& f:views){
                if(f.dots.empty())continue;
                if(!fit(f,map)){f.dots.clear();continue;}
                for(auto& d:f.dots){
                    sum[d.id]+=f.update(d.from)*d.w;
                    weight[d.id]+=d.w;
                }
            }
            for(size_t i=0;i<map.size();i++)if(weight[i]>=6)map[i]=sum[i]*(1./weight[i]);
        }
        return exportPoses(views,grid,origin,pivot,radius);
    }

    bool exportPoses(const vector<View>& views,const M& grid,V origin,V pivot,double radius){
        corrections.resize(views.size());
        V middle=grid.t()*pivot+origin;
        for(size_t i=0;i<views.size();i++){
            auto& f=views[i];if(f.dots.empty())continue;
            M r=grid*f.update.R*grid.t();
            V shift=grid*(f.update(middle)-middle);
            // Only small angular increments are eligible. Use the sine
            // vector for the bounded update and reconstruct an exact rotation.
            if(cv::trace(r)<2.9998)continue;
            V angle=.5*V(r(2,1)-r(1,2),r(0,2)-r(2,0),r(1,0)-r(0,1));
            double extent=length(shift)+radius*length(angle);
            if(!(extent>1.e-5&&extent<.55))continue;
            double scale=min({1.,.20/extent,.003/max(1.e-8,length(angle))});
            bound=max(bound,scale*extent);
            auto& c=corrections[i];
            c.R=passfit::rotation(angle*scale);
            c.t=pivot+scale*shift-c.R*pivot;
            moved++;
        }
        return moved>=18;
    }
};
