// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "live_surface.hpp"
#include "stereo.hpp"

// The range guide is independent of the point budget and registration.
// Distance is optical Z, measured before the recorder drops any samples.
// Guiding limits are working targets, not an accuracy specification.
namespace guide {
struct Range {
    enum Source {None,Part,Center,Surface,Plate};
    static constexpr int bins=48,first=180,last=420,step=5;
    int source=0,low=250,high=300,nearMM=200,farMM=400;
    int mm=0,rawMM=0,sites=0,lo=0,hi=0;
    array<int,bins> hist{};
    bool valid()const{return source!=None&&mm>0;}
    bool usable()const{return valid()&&source!=Plate;}
    int shift()const{return usable()?clamp(mm,low,high)-mm:0;}
    string type()const{
        switch(source){
        case Part:return "part";
        case Center:return "center";
        case Surface:return "surface";
        case Plate:return "plate";
        default:return "none";
        }
    }
    string state()const{
        return !valid()?"no_signal":source==Plate?"plate_only":mm<low?"move_back":mm>high?"move_closer":"in_range";
    }
    string instruction()const{
        if(!valid())return "Aim at a visible surface";
        if(source==Plate)return "Aim at the part";
        if(mm<low)return "Move back "+to_string(low-mm)+" mm";
        if(mm>high)return "Move closer "+to_string(mm-high)+" mm";
        return "In range";
    }
    void limits(int nearZ,int farZ){
        nearMM=nearZ;farMM=farZ;
        low=max(nearZ,250);high=min(farZ,300);
        if(high-low<min(16,farZ-nearZ)){
            int inset=(farZ-nearZ)/4;
            low=nearZ+inset;high=farZ-inset;
        }
    }
    string json()const{
        ostringstream s;
        s<<"{\"source\":"<<quoted(type())<<",\"state\":"<<quoted(state())
         <<",\"mm\":"<<(valid()?to_string(mm):"null")
         <<",\"raw_mm\":"<<(valid()?to_string(rawMM):"null")
         <<",\"target_mm\":["<<low<<","<<high<<"],\"move_back_mm\":"<<(usable()?to_string(shift()):"null")
         <<",\"sites\":"<<sites<<",\"guidance\":"<<quoted(instruction());
        if(valid())s<<",\"p10_mm\":"<<lo<<",\"p90_mm\":"<<hi;
        s<<"}";return s.str();
    }
};

struct Meter {
    double last=-1,smooth=0;
    int previous=0;
    // Give each small image tile one vote. A bright laser trace along a
    // plate edge should not outweigh a collection of dim part surfaces.
    struct Grid {
        struct Bin {float z=0;int n=0;};
        array<Bin,40*32> bins{};
        int cells=0,total=0;
        void add(int k,float z){
            Bin& b=bins[k];cells+=!b.n;total++;
            b.z+=z;b.n++;
        }
        bool enough()const{return cells>=5&&total>=14;}
    };
    Range update(const Sample& s,const Stereo& camera,cv::Rect roi,int nearZ,int farZ,double now){
        Range r;r.limits(nearZ,farZ);
        Tracker plane;
        if(s.markers.size()>=5&&s.markers.size()<=24)plane.seed(s.markers);
        bool base=plane.flat&&-plane.normal.dot(plane.center)>40;
        Grid part,center,all,plate;
        auto consider=[&](P p){
            if(!(p[2]>=160&&p[2]<=470))return;
            double x=.5*(p[0]*camera.fx/p[2]+camera.cx),y=.5*(p[1]*camera.fx/p[2]+camera.cy);
            if(!(x>=0&&x<640&&y>=0&&y<512&&roi.contains(cv::Point(int(x),int(y)))))return;
            int k=int(x)/16+40*(int(y)/16);
            bool middle=abs(x-roi.x-.5*roi.width)<.26*roi.width&&
                        abs(y-roi.y-.5*roi.height)<.26*roi.height;
            if(base){
                double h=plane.normal.dot(V(p)-plane.center);
                if(h<1.){
                    if(abs(h)<1.5)plate.add(k,p[2]);
                    return;
                }
                if(middle)part.add(k,p[2]);
            }
            all.add(k,p[2]);
            if(middle)center.add(k,p[2]);
        };
        for(P p:s.xyz)consider(p);
        for(P p:s.outside)consider(p);
        const Grid *g=nullptr;
        if(base&&part.enough()){g=&part;r.source=Range::Part;}
        else if(center.enough()){g=&center;r.source=Range::Center;}
        else if(all.enough()){g=&all;r.source=base?Range::Part:Range::Surface;}
        else if(base&&plate.enough()){g=&plate;r.source=Range::Plate;}
        if(!g){previous=0;last=-1;return r;}
        vector<float> z;z.reserve(g->cells);
        for(auto& b:g->bins)if(b.n){
            float a=b.z/b.n;
            z.push_back(a);
            r.hist[clamp((int(a)-Range::first)/Range::step,0,Range::bins-1)]++;
        }
        sort(z.begin(),z.end());
        r.sites=int(z.size());
        r.lo=cvRound(z[z.size()/10]);r.hi=cvRound(z[z.size()*9/10]);
        double d=.5*(z[z.size()/2]+z[(z.size()-1)/2]);
        r.rawMM=cvRound(d);
        double dt=now-last;
        if(previous!=r.source||last<0||dt<=0||dt>.45||abs(d-smooth)>45)smooth=d;
        else smooth+=(d-smooth)*(1-exp(-dt/(abs(d-smooth)>12?.06:.115)));
        r.mm=cvRound(smooth);last=now;previous=r.source;
        return r;
    }
};

struct Stats {
    Range range;
    Coverage::Sweep sweep;
    enum Phase {Preview,Scanning,Lost,Paused};
    int phase=Preview,visible=0,matched=0,lines=0,fps=0,frames=0,seconds=0,limit=0;
    int blue=0,red=0,seen=0,limited=0,object=-1,plate=0,temporary=0;
    int autoSurface=0,adjusted=0,lowGain=0,support=0,capacityPct=100;
    ULONGLONG tick=0;
    // Rectified left camera, in full-resolution pixels. A frame pose
    // maps camera coordinates into the coordinates of the coverage map.
    double fx=1622.066284,cx=356.07486,cy=498.80905;
    double r[9]={1,0,0,0,1,0,0,0,1},t[3]={};
    void setPose(const Pose& p){
        copy_n(p.R.val,9,r);copy_n(p.t.val,3,t);
    }
    Pose pose()const{return {M(r),V(t)};}
    int gold()const{return seen-red-blue;}
    bool stale()const{return tick&&GetTickCount64()-tick>650;}
};
struct Dot {
    float x,y,z;
    unsigned char b,g,r,live;
    signed char dx,dy,dz,support;
};
static_assert(sizeof(Dot)==20);
struct View {
    static constexpr size_t capacity=160000;
    Stats stats;
    vector<Dot> dots;
    void append(P p,cv::Vec4b c,bool live,P ray={}){
        auto octet=[](float d){return static_cast<signed char>(cvRound(clamp(d,-1.f,1.f)*127));};
        dots.push_back({p[0],p[1],p[2],c[0],c[1],c[2],(unsigned char)live,
                        octet(ray[0]),octet(ray[1]),octet(ray[2]),0});
    }
    // Cells stay in insertion order. Sampling only affects drawing.
    // A paused or lost frame never changes the registered geometry.
    void points(const Coverage& c,const Cloud& preview,const LiveSurface* live=nullptr){
        dots.clear();
        stats.autoSurface=live!=nullptr;stats.adjusted=0;
        stats.lowGain=c.plateau();stats.support=c.mapScore();
        stats.seen=int(c.cells.size());stats.blue=c.blue;stats.red=c.red;
        stats.limited=c.limited;stats.plate=c.plate;stats.sweep=c.sweep;
        if(c.cells.empty()){
            if(stats.frames>0)return;
            size_t stride=1+preview.size()/12000;
            for(size_t j=0;j<preview.size();j+=stride)append(preview[j],{192,235,106,255},true);
            return;
        }
        // No second layer of laser hits on top of the coverage map. Keep
        // confirmed dots first when a large scene exceeds the shared budget.
        size_t total[2]={size_t(stats.gold()),size_t(stats.blue)};
        size_t confirmed=min(total[1],capacity);
        size_t quota[2]={min(total[0],capacity-confirmed),confirmed},acc[2]{};
        dots.reserve(quota[0]+quota[1]);
        for(const auto& cell:c.cells){
            if(cell.frames<2)continue;
            int group=cell.blue();
            acc[group]+=quota[group];
            if(acc[group]<total[group]||!quota[group])continue;
            acc[group]-=total[group];
            P p=cell.mean;
            if(group&&live){
                size_t ix=&cell-c.cells.data();
                if(ix<live->sites.size()){
                    P shift=live->sites[ix].offset;
                    p+=shift;stats.adjusted+=shift.dot(shift)>1.e-8f;
                }
            }
            append(p,Coverage::color(cell),false,cell.firstRay);
            dots.back().support=static_cast<signed char>(1+cvRound(100*cell.support()));
        }
    }
};
} // namespace guide
