// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "engine.hpp"
#include "refine.hpp"

// Estimate relative pose noise by withholding one matched dot in each
// eligible view. The world map is common to both fits, so these residuals
// quantify repeatability on this recording, not absolute 3D error.
inline string checkPoses(const Capture& c,const vector<Observation>& obs){
    Capture training;training.world=c.world;
    vector<Observation> inputs;
    vector<pair<V,V>> hold;
    size_t cursor=0;
    for(auto& frame:c.frames){
        while(cursor<obs.size()&&obs[cursor].time<frame.seconds)cursor++;
        if(cursor==obs.size()||obs[cursor].time!=frame.seconds)continue;
        const auto& sample=obs[cursor];
        auto pairs=nearest(sample.dots,c.world,frame.pose,.78);
        if(pairs.size()<6)continue;
        auto [a,b]=pairs[cursor%pairs.size()];
        pairs.erase(pairs.begin()+cursor%pairs.size());
        auto p=rigid(sample.dots,c.world,pairs);
        if(length(p.t)>2000)continue;
        double ss=0;
        for(auto [j,k]:pairs){V d=p(sample.dots[j])-c.world[k];ss+=d.dot(d);}
        Frame f{p,{},sqrt(ss/pairs.size())};f.seconds=sample.time;
        training.frames.push_back(move(f));
        inputs.push_back({sample.time,sample.dots,{}});
        inputs.back().dots.erase(inputs.back().dots.begin()+a);
        hold.emplace_back(sample.dots[a],c.world[b]);
    }
    auto p95=[&](){
        vector<double> e;
        for(size_t i=0;i<hold.size();i++)
            e.push_back(length(training.frames[i].pose(hold[i].first)-hold[i].second));
        sort(e.begin(),e.end());
        return e.empty()?"null":to_string(e[e.size()*95/100]);
    };
    string baseline=p95();
    int tested=stabilize(training,inputs);
    return "{\"ok\":true,\"held_out\":"+to_string(hold.size())+",\"adjusted\":"+to_string(tested)+
        ",\"baseline_p95_mm\":"+baseline+",\"adjusted_p95_mm\":"+p95()+"}";
}

// Replay observations without initializing USB or touching a live session.
inline string retrackStream(istream& in,bool save,bool audit,bool poses,Capture* output=nullptr){
    char tag[4];
    if(!in.read(tag,4)||memcmp(tag,"IFV1",4))throw runtime_error("Expected IFV1 observations");
    Tracker t;Capture c;Coverage coverage;
    double previous=-1,begin=nowSec(),maxStep=0;
    int four=0,seen=0;uint64_t total=0;
    vector<double> errors;vector<Observation> all;
    while(in.peek()!=EOF){
        double seconds;uint32_t n[2];
        if(!in.read((char*)&seconds,8)||!in.read((char*)n,8)||n[0]>128||n[1]>20000||
            !(seconds>previous&&seconds<=200)||++seen>10000||(total+=n[1])>8100000)
            throw runtime_error("Invalid observation");
        previous=seconds;
        Points dots(n[0]);Cloud samples(n[1]);
        if(!in.read((char*)dots.data(),24*n[0])||!in.read((char*)samples.data(),12*n[1]))
            throw runtime_error("Short observation");
        for(auto p:dots)if(!(p.dot(p)<1e7&&p[2]>0))throw runtime_error("Invalid marker");
        for(auto p:samples)if(!(p.dot(p)<1e7&&p[2]>0))throw runtime_error("Invalid sample");
        auto pose=t.update(dots);
        all.push_back({seconds,move(dots),samples});
        if(!pose||samples.size()<40){c.rejected++;continue;}
        if(!c.frames.empty()){
            M delta=pose->R*c.frames.back().pose.R.t();
            maxStep=max(maxStep,acos(clamp((cv::trace(delta)-1)*.5,-1.,1.))*180/CV_PI);
        }
        four+=t.support==4;
        errors.push_back(t.error);
        c.samples+=int(samples.size());c.frames.push_back({*pose,move(samples),t.error});
        c.frames.back().seconds=seconds;
    }
    c.world=t.world;c.processed=seen;c.duration=previous;c.profile="replay";
    int online=int(c.frames.size());
    MovingFit fit;bool refined=fit.fit(all,c);
    discardIsolated(c);
    if(!c.samples)throw runtime_error("No registered samples");
    if(audit)return checkPoses(c,all);
    c.stabilized=stabilize(c,all);
    if(output){*output=move(c);return {};}
    double gap=0;
    coverage.rebuild(c);
    if(refined||c.isolated||c.stabilized){
        errors.clear();maxStep=0;four=0;
        size_t cursor=0;
        for(size_t i=0;i<c.frames.size();i++){
            errors.push_back(c.frames[i].error);
            while(cursor<all.size()&&all[cursor].time<c.frames[i].seconds)cursor++;
            if(cursor<all.size())four+=nearest(all[cursor].dots,c.world,c.frames[i].pose,.78).size()==4;
            if(!i)continue;
            M d=c.frames[i].pose.R*c.frames[i-1].pose.R.t();
            maxStep=max(maxStep,acos(clamp((cv::trace(d)-1)*.5,-1.,1.))*180/CV_PI);
        }
    }
    for(size_t i=1;i<c.frames.size();i++)gap=max(gap,c.frames[i].seconds-c.frames[i-1].seconds);
    double spread=0;V center=meanPt(c.world);M cov=M::zeros(),axes;V vals;
    for(auto p:c.world)cov+=(p-center)*(p-center).t();
    cv::eigen(cov,vals,axes);spread=sqrt(max(0.,vals[2])/c.world.size());
    if(save)saveCapture(c,outputDir);
    ostringstream o;o<<"{\"ok\":true,\"id\":"<<quoted(c.base.filename().string())<<","<<c.metrics()
      <<",\"four_markers\":"<<four<<",\"flat\":"<<(coverage.plate?"true":"false")<<",\"plane_rms_mm\":"<<spread
      <<",\"online\":"<<online<<",\"refined\":"<<(refined?"true":"false")<<",\"gap_s\":"<<gap
      <<",\"leading_gap_s\":"<<c.frames.front().seconds<<",\"trailing_gap_s\":"<<previous-c.frames.back().seconds
      <<",\"max_step_deg\":"<<maxStep<<",\"marker_median_mm\":"<<median(errors)<<","<<coverage.metrics()
      <<",\"elapsed_s\":"<<nowSec()-begin;
    if(poses){
        o<<setprecision(17)<<",\"markers\":[";
        bool first=true;
        for(auto p:c.world){
            if(!first)o<<",";
            o<<"["<<p[0]<<","<<p[1]<<","<<p[2]<<"]";first=false;
        }
        o<<"],\"trajectory\":[";first=true;
        for(const auto& f:c.frames){
            if(!first)o<<",";
            o<<"["<<f.seconds<<","<<f.error;
            for(int i=0;i<3;i++)o<<","<<f.pose.R(i,0)<<","<<f.pose.R(i,1)<<","<<f.pose.R(i,2)<<","<<f.pose.t[i];
            o<<"]";first=false;
        }
        o<<"]";
    }
    o<<"}";
    return o.str();
}
inline string retrack(fs::path path,bool save,bool audit=false,bool poses=false){
    ifstream in(path,ios::binary);
    return retrackStream(in,save,audit,poses);
}
// An explicit replay request reconstructs the timed views in memory. An
// NPZ always uses the archived poses, even if a sibling replay is present.
inline Capture loadSource(const fs::path& path){
    if(path.extension()!=L".bin")return loadScan(path);
    auto name=path.filename().wstring();
    if(name.size()<=10||name.substr(name.size()-10)!=L"_views.bin")
        throw runtime_error("Select a recorded _views.bin file.");
    ifstream input(path,ios::binary);
    Capture c;
    retrackStream(input,false,false,false,&c);
    c.base=path.parent_path()/name.substr(0,name.size()-10);
    return c;
}
