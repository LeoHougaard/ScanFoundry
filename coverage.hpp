// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "store.hpp"
#include <unordered_map>

// Surface evidence in the registered coordinate system. No claim can be
// made about unseen surfaces, so report counts rather than "% complete".
struct Coverage {
    // The camera centers recorded by tracking give a separate measure of
    // where the part was viewed from. Do not credit angles traversed while
    // tracking was lost, or infer that hidden surfaces have been scanned.
    struct Sweep {
        static constexpr int sectors=24,secondAngle=12;
        unsigned mask=0,secondMask=0;
        int current=-1,count=0,frames=0,low=0,high=0,elevation=-1,secondCount=0;
        string json()const{
            ostringstream out;
            out<<"{\"sectors\":"<<sectors<<",\"observed\":"<<count<<",\"qualifying_frames\":"<<frames
               <<",\"sector_degrees\":"<<360/sectors<<",\"current\":"<<current<<",\"seen\":[";
            bool first=true;
            for(int i=0;i<sectors;i++)if(mask&(1u<<i)){
                if(!first)out<<",";
                out<<i;first=false;
            }
            out<<"],\"second_height\":"<<secondCount<<",\"min_separation_deg\":"<<secondAngle
               <<",\"seen_at_two_heights\":[";
            first=true;
            for(int i=0;i<sectors;i++)if(secondMask&(1u<<i)){
                if(!first)out<<",";
                out<<i;first=false;
            }
            out<<"]";
            if(elevation>=0)out<<",\"current_elevation_deg\":"<<elevation;
            if(frames)out<<",\"elevation_p10_deg\":"<<low<<",\"elevation_p90_deg\":"<<high;
            out<<"}";return out.str();
        }
    } sweep;
    int visits[Sweep::sectors]{},elevations[91]{};
    unsigned char levels[Sweep::sectors][91]{};
    V initial{};
    void observe(const Frame& f,V camera,int elevated){
        sweep.current=sweep.elevation=-1;
        if(!plate||elevated<12||f.flipped||!f.hasFit||f.fitVariance()>.32*.32)return;
        V ray=camera-origin;
        double height=normal.dot(ray);
        V flat=ray-height*normal;
        double radius=length(flat);
        if(height<12||radius<35||radius<height*.25)return;
        flat*=1./radius;
        if(!sweep.frames)initial=flat;
        double angle=atan2(normal.dot(initial.cross(flat)),initial.dot(flat));
        int i=(int(round(angle*Sweep::sectors/(2*CV_PI)))+Sweep::sectors)%Sweep::sectors;
        sweep.current=i;
        if(++visits[i]==3){sweep.mask|=1u<<i;sweep.count++;}
        sweep.frames++;
        sweep.elevation=int(round(atan2(height,radius)*180/CV_PI));
        elevations[sweep.elevation]++;
        // A second height must be observed in this same azimuth sector.
        // The third lowest and third highest readings ignore brief spikes.
        if(!(sweep.secondMask&(1u<<i))){
            auto& hist=levels[i];auto& bin=hist[sweep.elevation];
            if(bin<3)bin++;
            int a=0,b=90;
            for(int n=0;a<90&&(n+=hist[a])<3;a++){}
            for(int n=0;b>0&&(n+=hist[b])<3;b--){}
            if(b-a>=Sweep::secondAngle){sweep.secondMask|=1u<<i;sweep.secondCount++;}
        }
        int cum=0;sweep.low=0;
        for(int k=0;k<=90;k++){
            cum+=elevations[k];
            if(cum*10<=sweep.frames)sweep.low=k+1;
            if(cum*10>sweep.frames*9){sweep.high=k;break;}
        }
    }
    static constexpr double spacing=.65;
    static constexpr int capacity=420000;
    struct Cell {
        P mean{},firstRay{},sum{};
        float scatter=0,fit2=0;
        int frames=0,hits=0;
        bool baseline=false;
        P rayMean{},lastView{};
        int visits=0;
        // Relative repeat support, not metrological uncertainty. Count one
        // observation per frame. A stationary hold earns little credit and
        // one unusual view among hundreds cannot provide the full baseline.
        float support()const{
            if(frames<2||!isfinite(fit2))return 0;
            float spread=max(0.f,1.f-rayMean.dot(rayMean));
            float angles=spread/(spread+.009f);
            float changes=float(visits-1)/max(1,visits+1);
            float independent=1.f+(frames-1)*(.09f+.91f*changes);
            float quality=1.f/(1.f+3.f*fit2/frames+14.f*max(0.f,scatter/frames-.081f));
            return clamp((independent-1)/(independent+3.f)*(.24f+.76f*angles)*quality,0.f,1.f);
        }
        bool blue()const{
            return frames>=4&&baseline&&fit2<=frames*.32f*.32f&&scatter<=frames*.30f*.30f;
        }
    };
    unordered_map<uint64_t,int> index;
    vector<Cell> cells;
    vector<int> touched;
    int blue=0,red=0;
    double supportSum=0;
    float recentGain=0,revisits=0;
    int mapScore()const{
        // Invisible single sightings include isolated returns and background.
        return cvRound(100*supportSum/max(1,int(cells.size())-red));
    }
    bool plateau()const{return revisits>.75f&&recentGain<.008f;}
    bool limited=false,plate=false,missingFits=false;
    V normal{},origin{};
    void usePlate(V n,V c){
        plate=true;normal=n;origin=c;
    }
    void detectPlate(const Points& markers){
        if(markers.size()<5)return;
        V c=meanPt(markers);M cov=M::zeros(),axes;V vals;
        for(V p:markers)cov+=(p-c)*(p-c).t();
        cv::eigen(cov,vals,axes);
        if(vals[1]<40*markers.size()||vals[2]>.16*markers.size())return;
        V n(axes(2,0),axes(2,1),axes(2,2));
        usePlate(n.dot(c)>0?-n:n,c);
    }
    static uint64_t key(V x){
        uint64_t k=0;
        for(int j=0;j<3;j++)k=(k<<21)|(uint64_t(int64_t(floor(x[j]/spacing)))&2097151);
        return k;
    }
    void add(const Frame& f){add(f,[](int,P){});}
    template<class Observe> void add(const Frame& f,Observe observeCell){
        missingFits|=!f.hasFit;
        touched.clear();
        // Bucket with the same precision as the NPZ pose. A cell boundary
        // must not change an evidence count just because the file reopened.
        Pose pose=f.pose;
        for(auto& v:pose.R.val)v=double(float(v));
        for(auto& v:pose.t.val)v=double(float(v));
        int elevated=0;
        for(P p:f.xyz){
            V x=pose(V(p));
            // Flipped data already had its own plate removed before the
            // landmark transform. Its underside can sit on the base plane.
            double z=plate?(x-origin).dot(normal):0.;
            if(plate&&z<(f.flipped?-2.:1.))continue;
            auto k=key(x);
            auto it=index.find(k);
            if(it==index.end()){
                if(cells.size()>=capacity){limited=true;continue;}
                it=index.emplace(k,int(cells.size())).first;
                cells.emplace_back();
            }
            auto &cell=cells[it->second];
            if(!cell.hits){
                touched.push_back(it->second);
                if(plate&&z>=2&&z<100&&(x-origin).dot(x-origin)-z*z<80*80)elevated++;
            }
            cell.hits++;cell.sum+=P(x);
        }
        observe(f,pose.t,elevated);
        float gain=0;int revisited=0;
        for(int i:touched){
            Cell& c=cells[i];
            blue-=int(c.blue());
            red+=int(c.frames==0)-int(c.frames==1);
            P x=c.sum*(1.f/c.hits);c.sum=P{};c.hits=0;
            float before=c.support();
            P ray=cv::normalize(P(pose.t)-x);
            c.rayMean+=(ray-c.rayMean)*(1.f/(c.frames+1));
            if(!c.visits||ray.dot(c.lastView)<.9961947f){c.visits++;c.lastView=ray;} // 5 degrees
            if(!c.baseline){
                if(!c.frames)c.firstRay=ray;
                else if(ray.dot(c.firstRay)<.999390827f)c.baseline=true; // 2 degrees
            }
            P delta=x-c.mean;
            c.mean+=delta*(1.f/++c.frames);
            c.scatter+=delta.dot(x-c.mean);
            c.fit2+=f.hasFit?float(f.fitVariance()):numeric_limits<float>::infinity();
            blue+=int(c.blue());
            float deltaSupport=c.support()-before;
            supportSum+=deltaSupport;
            if(c.frames>2){gain+=max(0.f,deltaSupport);revisited++;}
            observeCell(i,x);
        }
        if(touched.size()>=8){
            // Positive gains only. Lost agreement in one region must not
            // cancel useful new observations in another.
            revisits+=.04f*(float(revisited)/touched.size()-revisits);
            recentGain+=.04f*(gain/max(1,revisited)-recentGain);
        }
    }
    string metrics()const{
        ostringstream o;
        o<<"\"repeat_support\":"<<supportSum/max(1,int(cells.size())-red)
         <<",\"low_recent_gain\":"<<(plateau()?"true":"false")<<",\"observed_cells\":"<<cells.size()<<",\"blue_cells\":"<<blue
         <<",\"red_cells\":"<<red<<",\"gold_cells\":"<<cells.size()-red-blue
         <<",\"plate_excluded\":"<<(plate?"true":"false")
         <<",\"view_sweep\":"<<sweep.json()
         <<",\"missing_marker_fits\":"<<(missingFits?"true":"false")
         <<",\"cell_mm\":"<<spacing<<",\"coverage_limited\":"<<(limited?"true":"false");
        return o.str();
    }
    void rebuild(const Capture& c){
        *this=Coverage{};detectPlate(c.world);
        for(const auto& f:c.frames)add(f);
    }
    // Hold back entire batches, including adjacent frames, so points on a
    // single stripe cannot serve as their own verification.
    static string validate(const Capture& c,int batch){
        Coverage train,test;
        train.detectPlate(c.world);test.detectPlate(c.world);
        for(size_t i=0;i<c.frames.size();i++)((i/batch)%2?test:train).add(c.frames[i]);
        int totals[3]={},nearby[3]={};
        for(auto &cell:train.cells){
            int label=cell.blue()?2:cell.frames>1?1:0;
            totals[label]++;
            double best=100;
            for(int x=-1;x<=1;x++)for(int y=-1;y<=1;y++)for(int z=-1;z<=1;z++){
                auto it=test.index.find(key(V(cell.mean)+V(x,y,z)*spacing));
                if(it==test.index.end())continue;
                auto &other=test.cells[it->second];
                P delta=cell.mean-other.mean;
                best=min(best,double(delta.dot(delta)));
            }
            if(best<=.16)nearby[label]++;
        }
        ostringstream o;o<<"{\"ok\":true,\"batch\":"<<batch<<",\"limited\":"<<(train.limited||test.limited?"true":"false");
        const char* names[]={"red","gold","blue"};
        for(int j=0;j<3;j++)o<<",\""<<names[j]<<"\":{\"cells\":"<<totals[j]<<",\"within_04_mm\":"<<nearby[j]<<"}";
        o<<"}";return o.str();
    }
    // First sightings are still full measurements and still count in the
    // diagnostics. Only repeated cells have a visible coverage mark.
    inline static const cv::Vec4b confirmed{255,151,45,255},tentative{55,206,251,255};
    static cv::Vec4b gradient(float value){
        const cv::Vec4b teal{193,227,67,255};
        float t=clamp(value*2.f,0.f,2.f);
        auto a=t<1?tentative:teal,b=t<1?teal:confirmed;
        if(t>=1)t-=1;
        cv::Vec4b c;
        for(int k=0;k<4;k++)c[k]=cv::saturate_cast<uchar>(a[k]+t*(b[k]-a[k]));
        return c;
    }
    static cv::Vec4b color(const Cell& c){return c.blue()?confirmed:tentative;}
};
