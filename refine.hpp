// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "turntable.hpp"

// Revisit the marker observations after acquisition. Starting at the best
// distributed view lets a sparse start benefit from markers seen later.
struct MovingFit {
    vector<optional<Pose>> poses;
    Points world;
    V normal{},center{};
    int accepted=0,four=0;
    double worstGap=0;
    // A handful of bad dots in the first eligible view can stall a sparse,
    // non-planar scan. Retry from a well-supported interior view only if
    // normal tracking failed. Do not join separately seeded coordinate maps.
    static bool recoverSparse(const vector<Observation>& obs,Capture& result){
        if(obs.size()<40||result.frames.size()>=max<size_t>(20,obs.size()/20))return false;
        size_t seed=0;
        int best=0;
        for(size_t i=3;i+3<obs.size();i++){
            const auto& m=obs[i].dots;
            if(m.size()<5||m.size()>32||obs[i].points.size()<40)continue;
            int neighbors=0,score=0;
            for(size_t j=i-3;j<=i+3;j++){
                if(j==i||abs(obs[j].time-obs[i].time)>.3)continue;
                const auto& q=obs[j].dots;
                if(q.size()<5)continue;
                auto pairs=nearest(q,m,Pose{},10);
                if(pairs.size()<5)continue;
                auto fit=rigid(q,m,pairs);
                auto consistent=nearest(q,m,fit,.55);
                if(consistent.size()<5)continue;
                score+=int(consistent.size());neighbors++;
            }
            if(neighbors>=3&&score>best){seed=i;best=score;}
        }
        if(!best)return false;
        Tracker free;free.allowPlate=false;
        vector<Frame> frames;
        int samples=0;
        vector<double> errors;
        auto add=[&](size_t i){
            const auto& f=obs[i];
            auto pose=free.update(f.dots);
            if(!pose||f.points.size()<40)return;
            frames.push_back({*pose,f.points,free.error});
            frames.back().seconds=f.time;
            errors.push_back(free.error);samples+=int(f.points.size());
        };
        for(size_t i=seed;i<obs.size();i++)add(i);
        free.last=Pose{};free.loss=0;free.pending.clear();
        for(size_t i=seed;i-->0;)add(i);
        if(frames.size()<20||frames.size()<result.frames.size()*1.25+10||median(errors)>.25)return false;
        sort(frames.begin(),frames.end(),[](const Frame& a,const Frame& b){return a.seconds<b.seconds;});
        result.frames=move(frames);result.samples=samples;result.world=move(free.world);
        result.rejected=int(obs.size()-result.frames.size());
        result.movingRefined=true;
        return true;
    }
    bool fit(const vector<Observation>& obs,Capture& result){
        bool ok=fitInitial(obs,result);
        return recoverSparse(obs,result)||ok;
    }
    bool fitInitial(const vector<Observation>& obs,Capture& result){
        if(obs.size()<20)return false;
        // A handful of non-coplanar targets can initially look flat. Compare
        // an unconstrained track if the plate hypothesis loses most views.
        if(result.frames.size()*2<obs.size()){
            Tracker free;free.allowPlate=false;
            vector<Frame> fallback;int count=0;
            for(auto& f:obs){
                auto p=free.update(f.dots);
                if(!p||f.points.size()<40)continue;
                fallback.push_back({*p,f.points,free.error});fallback.back().seconds=f.time;count+=int(f.points.size());
            }
            if(fallback.size()>result.frames.size()*1.25+10){
                result.frames=move(fallback);result.samples=count;result.world=free.world;
                result.rejected=int(obs.size()-result.frames.size());
                result.movingRefined=true;
            }
        }
        size_t seed=0;double best=0;
        Tracker track;
        for(size_t i=0;i<obs.size();i+=4){
            const auto& points=obs[i].dots;
            if(points.size()<5||points.size()>32)continue;
            Tracker test;test.update(points);
            if(!test.flat)continue;
            M cov=M::zeros(),axes;V vals;
            for(V p:test.world)cov+=(p-test.center)*(p-test.center).t();
            cv::eigen(cov,vals,axes);
            double score=sqrt(vals[0]*vals[1])/(1.+vals[2]/test.world.size());
            if(score>best){seed=i;best=score;track=move(test);}
        }
        if(!best)return result.movingRefined;
        poses.resize(obs.size());poses[seed]=Pose{};
        for(size_t i=seed+1;i<obs.size();i++)poses[i]=track.update(obs[i].dots);
        track.last=Pose{};track.loss=0;track.pending.clear();
        for(size_t i=seed;i-->0;)poses[i]=track.update(obs[i].dots);
        normal=track.normal;center=track.center;
        // Only promote stable markers. A one-off detection can never
        // justify a new camera pose during the final solve.
        for(size_t i=0;i<track.world.size();i++)if(track.weight[i]>=6)world.push_back(track.world[i]);
        if(world.size()<5)return result.movingRefined;
        for(int pass=0;pass<4;pass++){
            Points sum(world.size());vector<double> weight(world.size());
            for(size_t i=0;i<obs.size();i++){
                if(!poses[i])continue;
                const auto& dots=obs[i].dots;
                auto pairs=nearest(dots,world,*poses[i],pass==0?1.15:.84);
                if(pairs.size()<5)continue;
                Pose p=rigid(dots,world,pairs);
                if(length(p.t)>2000)continue;
                poses[i]=p;
                for(auto [a,b]:pairs){
                    V q=p(dots[a]),delta=q-world[b];
                    double w=1/(1+delta.dot(delta)*9);
                    sum[b]+=q*w;weight[b]+=w;
                }
            }
            for(size_t j=0;j<world.size();j++)if(weight[j]>3)world[j]=sum[j]*(1./weight[j]);
        }
        Tracker retry;retry.world=world;retry.normal=normal;retry.center=center;retry.flat=true;
        retry.weight.assign(world.size(),30);
        vector<Frame> frames;int samples=0;double last=-1;
        for(size_t i=0;i<obs.size();i++){
            const auto& f=obs[i];
            if(poses[i])retry.last=*poses[i];
            retry.pending.clear(); // Freeze the map.
            auto pose=retry.update(f.dots);
            if(!pose||f.points.size()<40)continue;
            four+=retry.support==4;
            if(last>=0)worstGap=max(worstGap,f.time-last);
            last=f.time;
            frames.push_back({*pose,f.points,retry.error});
            frames.back().seconds=f.time;
            samples+=int(f.points.size());
        }
        accepted=int(frames.size());
        if(accepted<20||frames.size()<result.frames.size())return result.movingRefined;
        vector<double> original,updated;
        for(auto& f:result.frames)original.push_back(f.error);
        for(auto& f:frames)updated.push_back(f.error);
        if(original.size()>=20&&median(updated)>median(original)+.025)return result.movingRefined;
        result.movingRefined=true;
        result.frames=move(frames);result.samples=samples;
        result.rejected=int(obs.size())-accepted;result.world=world;
        return true;
    }
};

// Compare motion of four virtual points spread around the part. A single
// bad marker fit often looks like an instantaneous rotation followed by an
// equally large reversal. Never invent a pose during a gap or a regrip.
inline void discardIsolated(Capture& c){
    if(c.frames.size()<5||c.world.size()<4)return;
    V mid=meanPt(c.world);
    vector<unsigned char> skip(c.frames.size());
    auto camera=[](const Frame& f,V p){return f.pose.R.t()*(p-f.pose.t);};
    for(size_t i=2;i+2<c.frames.size();i++){
        const auto& a=c.frames[i-1];const auto& b=c.frames[i];const auto& d=c.frames[i+1];
        double dt=b.seconds-a.seconds,dt2=d.seconds-b.seconds;
        if(dt<.005||dt2<.005||dt>.125||dt2>.125||skip[i-1])continue;
        // After one missed sample, require two reliable flanking poses
        // and a much larger excursion before discarding a measurement.
        bool missed=dt>.075||dt2>.075;
        if(missed&&(dt+dt2>.19||b.error<.18||max(a.error,d.error)>.15||
                   a.seconds-c.frames[i-2].seconds>.075||c.frames[i+2].seconds-d.seconds>.075))continue;
        double peak=0;
        for(V q:{V(0,0,0),V(60,0,0),V(0,60,0),V(0,0,60)}){
            V x=camera(a,mid+q),y=camera(b,mid+q),z=camera(d,mid+q);
            V before=camera(c.frames[i-2],mid+q),after=camera(c.frames[i+2],mid+q);
            V predicted=x+(z-x)*(dt/(dt+dt2));
            double typical=max({.18,length(x-before),length(z-after),.5*length(z-x)});
            if((y-x).dot(y-z)>0)peak=max(peak,length(y-predicted)/max(.65,2.2*typical));
        }
        if(peak>(missed?2.:1.))skip[i]=1;
    }
    size_t write=0;
    for(size_t i=0;i<c.frames.size();i++){
        if(skip[i]){c.isolated++;c.rejected++;c.samples-=int(c.frames[i].xyz.size());continue;}
        if(write!=i)c.frames[write]=move(c.frames[i]);
        write++;
    }
    c.frames.resize(write);
}

// Use adjacent *measured* poses as a weak prior on low-acceleration motion.
// Work about the marker centroid, never about the distant camera origin.
inline int stabilize(Capture& c,const vector<Observation>& obs){
    if(c.frames.size()<3||c.world.size()<5)return 0;
    V center=meanPt(c.world);
    vector<Pose> source;source.reserve(c.frames.size());
    for(const auto& f:c.frames)source.push_back(f.pose);
    auto at=[&](size_t i){return source[i].R.t()*(center-source[i].t);};
    size_t cursor=0;int changed=0;
    for(size_t i=1;i+1<c.frames.size();i++){
        auto& f=c.frames[i];
        if(f.error<.015)continue; // Already tightly constrained by this view.
        double dt=f.seconds-c.frames[i-1].seconds,dt2=c.frames[i+1].seconds-f.seconds;
        if(min(dt,dt2)<.005||max(dt,dt2)>.070||max(dt,dt2)>min(dt,dt2)*1.8)continue;
        while(cursor<obs.size()&&obs[cursor].time<f.seconds)cursor++;
        if(cursor==obs.size()||obs[cursor].time!=f.seconds)continue;
        double a=dt/(dt+dt2);
        V mid=(1-a)*at(i-1)+a*at(i+1),point=at(i);
        M midR=(1-a)*source[i-1].R+a*source[i+1].R;
        double discrepancy=hypot(length(mid-point),cv::norm(midR-source[i].R)*40.);
        if(discrepancy>.7)continue;
        double beta=.60/(1+pow(discrepancy/.42,4));
        M U,Vt;V sv;
        cv::SVD::compute((1-beta)*source[i].R+beta*midR,sv,U,Vt);
        M R=U*Vt;
        if(cv::determinant(R)<0)continue;
        // The centroid is usually much better constrained than rotation.
        // Avoid averaging genuine translational acceleration between views.
        double linear=beta/(1+pow(length(mid-point)/max(.08,f.error*.7),4));
        Pose trial{R,center-R*((1-linear)*point+linear*mid)};
        const auto& dots=obs[cursor].dots;
        auto pairs=nearest(dots,c.world,source[i],.78);
        if(pairs.size()<4)continue;
        double ss=0;
        for(auto [j,k]:pairs){V diff=trial(dots[j])-c.world[k];ss+=diff.dot(diff);}
        double error=sqrt(ss/pairs.size());
        if(error>f.error+.035||error>.43)continue;
        f.pose=trial;f.error=error;changed++;
    }
    return changed;
}
