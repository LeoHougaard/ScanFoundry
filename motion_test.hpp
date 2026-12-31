// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "refine.hpp"

inline void testDiscontinuity(){
    for(int scenario=0;scenario<4;scenario++){
        Capture c;
        c.world={{-25,0,300},{25,0,300},{0,25,300},{0,-25,300}};
        for(int i=0;i<5;i++){
            bool spike=scenario==1?i>=2:i==2;
            Frame f{Pose{M::eye(),V(spike?3:0,0,0)},{{0,0,290}},i==2&&scenario!=2?.28:.09};
            f.seconds=.05*i+(i>=3?(scenario==3?.25:.06):0);
            c.frames.push_back(f);c.samples++;
        }
        discardIsolated(c);
        if(c.isolated!=(scenario==0?1:0)||c.samples!=int(c.frames.size()))
            throw runtime_error("Discontinuity check failed");
    }
}

// Known rigid targets separate from the markers used to recover each pose.
// A global rotation and translation of the entire pass do not affect scatter.
inline string motionTest(int seed,int scenario){
    mt19937 rng(seed);
    normal_distribution<double> noise(0,1);
    uniform_real_distribution<double> random(0,1);
    Points marks,targets;
    for(int i=0;i<16;i++){
        double a=2*CV_PI*(i+.45*random(rng))/16,r=36+34*random(rng);
        marks.emplace_back(r*cos(a),r*sin(a),scenario==3?random(rng)*18:0);
    }
    for(int j=0;j<6;j++)for(int i=0;i<8;i++){
        double a=2*CV_PI*i/8;
        targets.emplace_back(32*cos(a),32*sin(a),-4-9*j);
    }
    int count=480;
    Tracker track;Capture cap;vector<Observation> frames;
    for(int i=0;i<count;i++){
        double t=2*CV_PI*i/count;
        double tilt=.65+.28*sin(t*3)+.1*cos(t*6);
        if(scenario==2&&i>=count/2)tilt-=.48;
        M R=rotation({1,0,0},tilt)*rotation({0,0,1},t);
        V center(20*sin(t*2),14*cos(3*t),290+55*cos(t));
        if(scenario==5){
            center+=V(1.8*sin(17*t),.22*cos(39*t),.32*sin(91*t));
            R=rotation({0,1,0},.03*sin(16*t))*R;
        }
        if(scenario==6){
            center+=V(.28*((i%6)==1),.22*((i%9)==0),.34*((i%11)==2));
        }
        Observation obs{i*.05,{},{}};
        for(V p:marks){
            V q=R*p+center;
            if(random(rng)<(scenario==1?.42:.17)||q[1]<-43)continue;
            double sd=scenario==4?.18:.095;
            q+=V(noise(rng)*sd*.5,noise(rng)*sd*.5,noise(rng)*sd*1.6);
            obs.dots.push_back(q);
        }
        if(scenario==2&&i>210&&i<250&&obs.dots.size()>2)obs.dots.resize(2);
        if(random(rng)<.3)obs.dots.push_back(center+V(noise(rng)*45,noise(rng)*20,noise(rng)*38));
        shuffle(obs.dots.begin(),obs.dots.end(),rng);
        for(auto p:targets)obs.points.push_back(P(R*p+center));
        auto pose=track.update(obs.dots);
        if(pose){
            cap.frames.push_back({*pose,obs.points,track.error});
            cap.frames.back().seconds=obs.time;cap.samples+=int(obs.points.size());
        }
        frames.push_back(move(obs));
    }
    auto stats=[&](){
        Points mean(targets.size());
        for(auto& f:cap.frames)for(size_t i=0;i<targets.size();i++)mean[i]+=f.pose(V(f.xyz[i]));
        for(auto& p:mean)p*=1./max<size_t>(1,cap.frames.size());
        vector<double> dist;
        for(auto& f:cap.frames)for(size_t i=0;i<targets.size();i++)
            dist.push_back(length(f.pose(V(f.xyz[i]))-mean[i]));
        sort(dist.begin(),dist.end());
        ostringstream s;s<<"{\"views\":"<<cap.frames.size();
        if(!dist.empty())s<<",\"p95_mm\":"<<dist[dist.size()*95/100]<<",\"max_mm\":"<<dist.back();
        s<<"}";return s.str();
    };
    string online=stats();MovingFit fit;bool refined=fit.fit(frames,cap);
    cap.world=cap.world.empty()?track.world:cap.world;
    discardIsolated(cap);
    string before=stats();
    int adjusted=stabilize(cap,frames);
    ostringstream out;out<<"{\"ok\":true,\"seed\":"<<seed<<",\"scenario\":"<<scenario
        <<",\"online\":"<<online<<",\"before\":"<<before<<",\"adjusted\":"<<adjusted<<",\"final\":"<<stats()<<",\"refined\":"<<(refined?"true":"false")<<"}";
    return out.str();
}
