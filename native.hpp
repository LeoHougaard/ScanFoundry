// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <turbojpeg.h>
#include <array>
#include <vector>
#include <algorithm>
#include <fstream>
#include <filesystem>
#include <chrono>
#include <optional>
#include <numeric>
#include <atomic>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <set>
#include <random>
using namespace std;
namespace fs=std::filesystem;
using V=cv::Vec3d;
using P=cv::Vec3f;
using M=cv::Matx33d;
using Points=vector<V>;
using Cloud=vector<P>;
double nowSec(){return chrono::duration<double>(chrono::steady_clock::now().time_since_epoch()).count();}
struct Pose {
    M R=M::eye();
    V t={};
    V operator()(V p) const{return R*p+t;}
};
V meanPt(const Points &a){
    return accumulate(a.begin(),a.end(),V{})*(1./a.size());
}
using Matches=vector<pair<int,int>>;
double length(V p){return sqrt(p.dot(p));}
Pose rigid(const Points& src,const Points& dst,const Matches& pairs){
    V a={},b={};
    for(auto [i,j]:pairs){a+=src[i];b+=dst[j];}
    a*=1./pairs.size();b*=1./pairs.size();
    M cov=M::zeros();
    for(auto [i,j]:pairs)cov+=(src[i]-a)*(dst[j]-b).t();
    M U,T;V sv;
    cv::SVD::compute(cov,sv,U,T);
    if(sv[1]<20)return {M::eye(),{1e5,0,0}};
    M D=M::eye();
    if(cv::determinant(T.t()*U.t())<0)D(2,2)=-1;
    M rot=T.t()*D*U.t();
    return {rot,b-rot*a};
}
Matches nearest(const Points& src,const Points& dst,const Pose& p,double gate){
    Matches pairs;
    vector<double> d(dst.size(),gate*gate);
    vector<int> from(dst.size(),-1);
    for(int i=0;i<int(src.size());i++){
        V a=p(src[i]);double best=gate*gate;int which=-1;
        for(int j=0;j<int(dst.size());j++){
            V delta=a-dst[j];double e=delta.dot(delta);
            if(e<best){best=e;which=j;}
        }
        if(which>=0 && best<d[which]){d[which]=best;from[which]=i;}
    }
    for(int j=0;j<int(dst.size());j++)if(from[j]>=0)pairs.emplace_back(from[j],j);
    return pairs;
}

struct Tracker {
    Points world,pending;
    bool flat=false,allowPlate=true;
    V normal{},center{};
    // Identify a flat marker plate without letting a stereo mismatch tilt it.
    // Non-planar marker setups retain unconstrained six-axis tracking.
    void seed(const Points& src){
        world=src;
        if(!allowPlate||src.size()<5||src.size()>48)return;
        Points best;
        for(size_t i=0;i<src.size();i++)for(size_t j=0;j<i;j++)for(size_t k=0;k<j;k++){
            V n=(src[j]-src[i]).cross(src[k]-src[i]);
            if(length(n)<450)continue;
            n=cv::normalize(n);Points good;
            for(auto p:src)if(abs(n.dot(p-src[i]))<.55)good.push_back(p);
            if(good.size()>best.size())best=move(good);
        }
        if(best.size()<5||best.size()*4<src.size()*3)return;
        center=meanPt(best);M cov=M::zeros(),axes;V vals;
        for(auto p:best)cov+=(p-center)*(p-center).t();
        cv::eigen(cov,vals,axes);
        if(vals[1]<best.size()*40||vals[2]>best.size()*.09)return;
        normal={axes(2,0),axes(2,1),axes(2,2)};
        if(normal.dot(center)>0)normal=-normal;
        flat=true;world=move(best);
    }
    vector<int> weight;
    Pose last;
    int support=0,loss=0;
    double error=0;
    // With very few markers, one inaccurate point can dominate the tilt
    // even though the overall RMS passes. Test the highest residual against
    // the other observations, measured about the part rather than the lens.
    static bool unstable(const Points& src,const Points& map,const Matches& pairs,const Pose& pose){
        if(pairs.size()<5||pairs.size()>7)return false;
        double worst=.65;int index=-1;
        for(int k=0;k<int(pairs.size());k++){
            auto [i,j]=pairs[k];
            double e=length(pose(src[i])-map[j]);
            if(e>worst){worst=e;index=k;}
        }
        if(index<0)return false;
        Matches rest=pairs;
        rest.erase(rest.begin()+index);
        Pose other=rigid(src,map,rest);
        if(length(other.t)>2000)return true;
        auto [i,j]=pairs[index];
        if(length(other(src[i])-map[j])<.9)return false;
        V mid=meanPt(map);
        double displacement=length(other(pose.R.t()*(mid-pose.t))-mid);
        double rotation=cv::norm(other.R-pose.R);
        return hypot(displacement,rotation*(40/sqrt(3.)))>.6;
    }
    optional<Pose> update(const Points& src) {
        support=0;loss++;
        if(src.size()<4)return {};
        if(world.empty()){
            if(src.size()<5)return {};
            seed(src);weight.assign(world.size(),1);support=int(world.size());loss=0;
            return last;
        }
        Matches pairs=nearest(src,world,last,12);
        Pose pose=last;
        if(pairs.size()>=4){
            Matches keep;
            for(auto [i,j]:pairs){
                int votes=0;
                for(auto [u,v]:pairs)votes+=abs(length(src[i]-src[u])-length(world[j]-world[v]))<1.35;
                if(votes>=4)keep.emplace_back(i,j);
            }
            if(keep.size()>=4)pose=rigid(src,world,keep);
        }
        pairs=nearest(src,world,pose,1.2);
        if(pairs.size()<4 && loss>=3){
            // Reacquire by invariant triangle lengths when the turntable has moved.
            int best=3,tried=0;
            for(int i=0;i<(int)src.size() && tried<220;i++)
            for(int j=i+1;j<(int)src.size() && tried<220;j++){
                double edge=length(src[i]-src[j]);
                if(edge<22)continue;
                for(int u=0;u<(int)world.size() && tried<220;u++)
                for(int v=0;v<(int)world.size() && tried<220;v++){
                    if(abs(length(world[u]-world[v])-edge)>.8)continue;
                    for(int k=j+1;k<(int)src.size() && tried<220;k++){
                        if(length((src[k]-src[i]).cross(src[j]-src[i]))<200)continue;
                        for(int w=0;w<(int)world.size();w++){
                            if(abs(length(src[k]-src[i])-length(world[w]-world[u]))>.8 ||
                               abs(length(src[k]-src[j])-length(world[w]-world[v]))>.8)continue;
                            tried++;
                            Pose test=rigid(src,world,{{i,u},{j,v},{k,w}});
                            auto check=nearest(src,world,test,.95);
                            if((int)check.size()>best){best=int(check.size());pairs=check;pose=test;}
                            if(best>=6){tried=220;break;}
                        }
                    }
                }
            }
        }
        for(double gate:{1.05,.78}){
            if(pairs.size()<4)return {};
            pose=rigid(src,world,pairs);
            pairs=nearest(src,world,pose,gate);
        }
        if(pairs.size()<4)return {};
        pose=rigid(src,world,pairs);
        double ss=0;
        for(auto [i,j]:pairs){V v=pose(src[i])-world[j];ss+=v.dot(v);}
        error=sqrt(ss/pairs.size());
        if(error>.43 || (pairs.size()==4 && error>.30))return {};
        if(error>.30&&unstable(src,world,pairs,pose))return {};
        if(flat&&normal.dot(pose.t-center)<30)return {};
        if(pairs.size()==4){
            // Allow a short occlusion only when four well spread, already
            // tracked markers agree. Never bootstrap a map using four dots.
            if(loss>4||error>.24||!flat)return {};
            double area=0;
            V a=src[pairs[0].first];
            for(auto [i,j]:pairs)for(auto [u,v]:pairs)area=max(area,length((src[i]-a).cross(src[u]-a)));
            if(area<750||length(pose(last.R.t()*(center-last.t))-center)>15||cv::norm(pose.R-last.R)>.20)return {};
            support=4;last=pose;loss=0;pending.clear();return last;
        }
        support=int(pairs.size());
        Points fresh;
        for(V a:src){
            V q=pose(a);
            if(flat&&abs(normal.dot(q-center))>.78)continue;
            if(none_of(world.begin(),world.end(),[&](V b){return length(b-q)<8;}))fresh.push_back(q);
        }
        for(auto [i,j]:nearest(fresh,pending,Pose{},.6)){
            if(world.size()>=100)break;
            world.push_back((fresh[i]+pending[j])*.5);weight.push_back(2);
        }
        pending=move(fresh);
        for(auto [i,j]:pairs){
            if(weight[j]<24){weight[j]++;world[j]+=(pose(src[i])-world[j])*(1./weight[j]);}
        }
        last=pose;
        loss=0;
        return last;
    }
};
