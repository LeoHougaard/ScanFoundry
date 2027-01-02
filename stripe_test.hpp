// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "stereo.hpp"
#include "sampling.hpp"
namespace stripe {
struct Errors {
    vector<double> distance,edge,interior;
    int samples=0;
    void add(const Sample& s,const Stereo& cam,const vector<double>& depth){
        for(auto q:s.xyz){
            int y=cvRound(cam.fx*q[1]/q[2]+cam.cy);
            if(y<0||y>=int(depth.size()))throw runtime_error("Row outside stripe test");
            double e=abs(depth[y]-q[2]);
            int d=min(y%128,127-y%128);
            distance.push_back(e);(d<5?edge:interior).push_back(e);
            samples++;
        }
    }
    static double quantile(vector<double> x,double p){
        if(x.empty())throw runtime_error("Empty stripe test");
        auto mid=x.begin()+int((x.size()-1)*p);
        nth_element(x.begin(),mid,x.end());return *mid;
    }
    string json()const{
        ostringstream o;o<<"{\"samples\":"<<samples<<",\"median_mm\":"<<quantile(distance,.5)
            <<",\"p95_mm\":"<<quantile(distance,.95)<<",\"edge_p95_mm\":"<<quantile(edge,.95)
            <<",\"interior_p95_mm\":"<<quantile(interior,.95)<<"}";
        return o.str();
    }
};

inline void render(Stereo& cam,cv::RNG& rng,int index,vector<double>& depth,bool weak=false,bool mixed=false){
    constexpr int W=Stereo::W,H=Stereo::H;
    cv::Mat intensity(2*H,W,CV_32F);
    rng.fill(intensity,cv::RNG::NORMAL,17.,weak?1.25:cam.metal?1.6:2.);
    double z0=230+index*13.4;
    double step=.7+.55*(index%4);
    for(int y=0;y<H;y++){
        double z=z0+(y-512)*.017+step*((y/128)%2)+.5*sin(.026*y);
        depth[y]=z;
        double disparity=(cam.fx/z-cam.offset)/cam.invBase;
        for(int id=0;id<11;id++){
            // Use the measured two-camera line locus only to place a stripe.
            // The prescribed depth determines the true binocular disparity.
            auto p=cam.c[id][(5*y)/H];double u=640;
            double offset=.24*sin(.9*id+.3*index+.001*y);
            for(int it=0;it<4;it++){
                double r=(p[0]*u+p[1]*y+p[3])*u+(p[2]*y+p[4])*y+p[5]-1.3+offset;
                u-=(u-r-disparity)/(1-2*p[0]*u-p[1]*y-p[3]);
            }
            double amp=weak?2.55+.39*((id+index)%8):cam.metal?6.5+((id*17+index)%13):38.+(id*27+index)%101;
            // Several finishes on the same stereo row and along each line.
            if(mixed){
                int patch=(y/181+id+index)%3;
                if(patch==0)amp=72.;
                if(patch==1)amp=10.5;
                if(patch==2)amp=4.25;
            }
            for(int eye=0;eye<2;eye++){
                double center=u-eye*disparity+rng.gaussian(.08);
                double width=1.1+.65*(.5+.5*sin(1.2*id+.5*eye+.01*y));
                float* row=intensity.ptr<float>(y+eye*H);
                double strength=amp*max(.25,1.+rng.gaussian(.16));
                for(int x=max(0,int(center)-9);x<=min(W-1,int(center)+9);x++){
                    double d=(x-center)/width;
                    row[x]+=float(strength*exp(-.5*d*d));
                }
            }
        }
    }
    intensity.convertTo(cam.image,CV_8U);
}
inline string verifyFaint(Stereo& cam){
    constexpr int W=Stereo::W,H=Stereo::H;
    cv::RNG rng(9208);
    cam.image.create(2*H,W,CV_8U);
    rng.fill(cam.image,cv::RNG::UNIFORM,0,256);
    cam.image.rowRange(100,115).setTo(255);
    // The unrounded reference convolution has an integer value at each
    // pixel. This checks both ends of the vectorized loop, both cameras
    // and the scalar tail, including a fully saturated region.
    cv::Mat ref,k=(cv::Mat_<float>(1,5)<<1,4,6,4,1);
    cv::sepFilter2D(cam.image,ref,CV_32F,k,k);
    int pixels=0;
    for(int y=2;y<2*H-2;y++){
        unsigned short blurred[W];
        Faint::profile(cam.image,y,blurred);
        for(int x=1;x<W-1;x++){
            if(blurred[x]!=ref.at<float>(y,x))throw runtime_error("Faint profile differs from reference");
            pixels++;
        }
    }
    cam.metal=true;cam.preciseStripes=true;
    vector<double> depth(H);
    Errors extra;
    int existing=0,noise=0;
    auto run=[&](bool use){
        Sample sample;cam.faintReturns=use;
        cam.stripes(sample,200,400,{0,0,W/2,H/2});
        return sample;
    };
    for(int i=0;i<5;i++){
        render(cam,rng,2*i,depth,true);
        Sample standard=run(false),sensitive=run(true);
        if(sensitive.xyz.size()<standard.xyz.size()||
           !equal(standard.xyz.begin(),standard.xyz.end(),sensitive.xyz.begin())||
           !equal(standard.pixels.begin(),standard.pixels.end(),sensitive.pixels.begin()))
            throw runtime_error("Strong detection changed");
        existing+=int(standard.xyz.size());
        sensitive.xyz.erase(sensitive.xyz.begin(),sensitive.xyz.begin()+standard.xyz.size());
        extra.add(sensitive,cam,depth);
        rng.fill(cam.image,cv::RNG::NORMAL,17.,1.25);
        auto a=run(false).xyz.size(),b=run(true).xyz.size();
        noise+=int(b)-int(a);
    }
    if(!extra.samples)throw runtime_error("No faint detections");
    ostringstream o;
    o<<"{\"reference_pixels\":"<<pixels<<",\"unchanged_samples\":"<<existing
     <<",\"extra_in_noise\":"<<noise<<",\"added\":"<<extra.json()<<"}";
    return o.str();
}
inline string verifyMixed(Stereo& cam){
    constexpr int H=Stereo::H;
    cv::RNG rng(7821);
    cam.metal=cam.faintReturns=false;
    cam.preciseStripes=true;
    vector<double> depth(H);
    Errors added;
    int original=0,weak=0,faint=0,noise=0;
    cv::Rect roi(40,30,555,456);
    auto run=[&](bool automatic){
        cam.autoSurface=automatic;
        Sample sample;cam.stripes(sample,210,375,roi);
        return sample;
    };
    for(int i=0;i<6;i++){
        render(cam,rng,2*i,depth,true,true);
        auto bright=run(false),mixed=run(true);
        size_t n=bright.xyz.size();
        if(mixed.xyz.size()!=n+mixed.sensitive+mixed.recovered||mixed.xyz.size()!=mixed.pixels.size()||
           !equal(bright.xyz.begin(),bright.xyz.end(),mixed.xyz.begin())||
           !equal(bright.pixels.begin(),bright.pixels.end(),mixed.pixels.begin()))
            throw runtime_error("Mixed returns displaced a strong sample");
        if(mixed.lines>11)throw runtime_error("Counting one emitter twice");
        for(auto pixel:mixed.pixels)if(!roi.contains(pixel))throw runtime_error("Mixed return escaped ROI");
        for(P p:mixed.xyz)if(p[2]<210||p[2]>375)throw runtime_error("Mixed return escaped depth interval");
        original+=int(n);weak+=mixed.sensitive;faint+=mixed.recovered;
        mixed.xyz.erase(mixed.xyz.begin(),mixed.xyz.begin()+n);
        added.add(mixed,cam,depth);
        rng.fill(cam.image,cv::RNG::NORMAL,17.,1.25);
        noise+=int(run(true).xyz.size());
    }
    if(!original||!weak||!faint)throw runtime_error("Missing return class in automatic mode");
    ostringstream o;
    o<<"{\"unchanged_samples\":"<<original<<",\"sensitive\":"<<weak<<",\"faint\":"<<faint
     <<",\"noise_samples\":"<<noise<<",\"added\":"<<added.json()<<"}";
    return o.str();
}
inline string test(const fs::path& dir){
    {
        Cloud points;
        for(int i=0;i<5000;i++)points.emplace_back(.01f*i,0.f,i%5==0?270.f:300.f);
        Points dots{{-28,21,300},{-32,-19,300},{26,22,300},{30,-19,300},{0,33,300},{0,-33,300},{0,1,277}};
        auto copy=points;
        if(!sampleFrame(copy,dots,true)||copy.size()!=1550||
           count_if(copy.begin(),copy.end(),[](P p){return p[2]<290;})!=1000)
            throw runtime_error("Part sampling failed");
        for(size_t i=1;i<copy.size();i++)if(copy[i][0]<=copy[i-1][0])
            throw runtime_error("Sample order changed");
        auto fallback=points,thin=points;
        if(sampleFrame(points,dots,false)||sampleFrame(fallback,{},true)||
           points.size()!=1550||points!=fallback)throw runtime_error("Uniform fallback failed");
        thin.resize(100);
        if(sampleFrame(thin,dots,true)||thin.size()!=100)throw runtime_error("Short frame changed");
        auto automatic=[&](int spread,int part,bool expect){
            Cloud source;
            for(int i=0;i<3200;i++){
                int sector=(i%4)%spread;
                source.emplace_back((sector&1?1.f:-1.f)*(20.f+i%13),
                                    (sector&2?1.f:-1.f)*(17.f+i%23),
                                    i<72?300.f:i<72+part?278.f:347.f);
            }
            auto original=source;
            sampleFrame(original,dots,false);
            if(sampleFrame(source,dots,false,true)!=expect||source.size()!=1550)
                throw runtime_error("Everyday part sample budget");
            if(!expect&&source!=original)throw runtime_error("Uncertain plate changed samples");
            if(expect&&count_if(source.begin(),source.end(),[](P p){return p[2]<290;})!=min(part,1240))
                throw runtime_error("Everyday part sample priority");
        };
        automatic(4,300,true);automatic(4,1740,true);automatic(3,710,true);
        automatic(1,500,false);automatic(2,500,false);automatic(4,10,false);
        for(int total:{1551,1843,4727}){
            for(int above:{0,1,25,1240,1241,1350,total-1,total}){
                Cloud src;
                for(int i=0;i<total;i++)src.emplace_back(float(i),0.f,i<above?280.f:300.f);
                sampleFrame(src,dots,true);
                if(src.size()!=1550)throw runtime_error("Bad sample count");
                for(size_t i=1;i<src.size();i++)if(src[i][0]<=src[i-1][0])
                    throw runtime_error("Duplicate or unsorted sample");
            }
        }
    }
    Stereo cam(dir);
    ostringstream result;result<<"{\"synthetic\":true,\"ok\":true";
    for(bool metal:{false,true}){
        cam.metal=metal;
        Errors before,after;
        cv::RNG rng(metal?1189:4892);
        vector<double> depth(Stereo::H);
        for(int k=0;k<11;k++){
            render(cam,rng,k,depth);
            for(bool use:{false,true}){
                cam.preciseStripes=use;
                Sample sample;
                cam.stripes(sample,200,400,{0,0,640,512});
                (use?after:before).add(sample,cam,depth);
            }
        }
        if(before.samples<10000||after.samples!=before.samples)
            throw runtime_error("Unexpected synthetic stripe coverage");
        result<<(metal?",\"metal\":" : ",\"standard\":")<<"{\"original\":"<<before.json()<<",\"refined\":"<<after.json()<<"}";
    }
    result<<",\"faint\":"<<verifyFaint(cam)<<",\"mixed\":"<<verifyMixed(cam)<<"}";return result.str();
}
} // namespace stripe
