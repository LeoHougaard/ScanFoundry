// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "stereo.hpp"
#include "turntable.hpp"
#include "light_planes.hpp"

namespace plate {
// The previously fitted laser plane cannot tell whether *all* the stripes
// are displaced relative to features used for camera tracking. A separate
// plane fitted to the binocular dot centres supplies that reference. It can
// still share camera-model errors with the lasers.
struct DepthReference {
    array<double,11> bias;
    double rms=NAN;
    DepthReference(){bias.fill(NAN);}
    void measure(const Points& dots,const Sample& sample,double fx,double invBase,LightView& light){
        // The near pose can crop the supplied 25 mm grid to 14 dots.
        // Require extra spread and flatness when only a small patch fits.
        if(dots.size()<14 || sample.xyz.size()!=sample.stripe.size())return;
        bool cropped=dots.size()<18;
        V n;double d=0;
        Points inliers=dots;
        double spread=0;
        for(double limit:{.6,.4,.3,0.}){
            if(inliers.size()<(cropped?12u:16u) || inliers.size()*10<dots.size()*7)return;
            V center=meanPt(inliers),vals;M cov=M::zeros(),axes;
            for(auto p:inliers)cov+=(p-center)*(p-center).t();
            if(!cv::eigen(cov*(1./inliers.size()),vals,axes) || vals[1]<(cropped?350:300))return;
            n={axes(2,0),axes(2,1),axes(2,2)};
            if(n[2]<0)n=-n;
            d=center.dot(n);
            spread=sqrt(max(0.,vals[2]));
            if(!limit)break;
            inliers.clear();
            for(auto p:dots)if(abs(p.dot(n)-d)<limit)inliers.push_back(p);
        }
        if(n[2]<.75||d<150||spread>(cropped?.14:.18))return;
        rms=spread;
        light.collect(sample,n,d,fx,invBase);
        array<vector<double>,11> sites;
        // Solve the rectified disparity change needed to put the measured
        // ray p on n.p=d. Positive correction brings a laser sample nearer.
        for(size_t k=0;k<sample.xyz.size();k++){
            V p=sample.xyz[k];int id=sample.stripe[k];
            if(id<0||id>=11||p[2]<=0)continue;
            double offset=p.dot(n)-d;
            if(abs(offset)<1.)sites[id].push_back(fx*offset/(invBase*d*p[2]));
        }
        for(int j=0;j<11;j++)if(sites[j].size()>=25)bias[j]=median(sites[j]);
    }
};

struct DepthValidation {
    bool available=false,improved=false;
    double before=0,after=0;
    // Check the common disparity separately from any accepted scale or
    // relative-line change. The first five poses are the only fit inputs.
    template<class Readings>
    void evaluate(const Readings& views,const Correction& active,Correction& proposed){
        *this=DepthValidation{};
        if(views.size()!=8)return;
        vector<double> train;
        for(int i=0;i<5;i++){
            vector<double> shifts;
            for(int j=0;j<11;j++){
                double x=views[i].reference.bias[j]-views[i].bias[j];
                if(isfinite(x))shifts.push_back(x);
            }
            if(shifts.size()>=8)train.push_back(median(shifts));
        }
        if(train.size()<4)return;
        double shift=median(train);
        Correction trial=proposed;
        for(double& b:trial.bias)b+=shift-trial.common;
        trial.common=shift;
        auto rms=[&](int i,const Correction& c){
            double ss=0;int count=0;
            for(int j=0;j<11;j++){
                double x=views[i].reference.bias[j];
                if(!isfinite(x))continue;
                ss+=pow(x-c.bias[j],2);count++;
            }
            return count>=8?sqrt(ss/count):numeric_limits<double>::infinity();
        };
        bool stable=trial.valid();
        for(auto x:train)if(abs(x-shift)>.14)stable=false;
        double sum=0,relative=0,next=0;
        for(int i=5;i<8;i++){
            double a=rms(i,active),b=rms(i,proposed),c=rms(i,trial);
            if(!isfinite(a))return;
            sum+=a*a;relative+=b*b;next+=c*c;
            // The common term must earn its own improvement even after
            // accounting for the proposed relative-line correction.
            if(c+.01>min({a,b,.26}) || c>rms(i,Correction{})+.01)stable=false;
        }
        available=true;
        before=sqrt(sum/3);after=sqrt(relative/3);
        if(stable && sqrt(next/3)+.035<.75*min(before,after)){
            proposed=trial;after=sqrt(next/3);improved=true;
        }
    }
};
} // namespace plate
