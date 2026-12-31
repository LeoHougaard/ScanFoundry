// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "coverage.hpp"

// Decide which original measurements can support reconstruction. Never
// resample the display cloud or modify the recorded frames.
struct MeshEvidence {
    enum Mode {Adaptive,Blue,All};
    Mode mode=All;
    bool applied=false;
    size_t tested=0,verified=0,remoteSamples=0;
    string reason;
    const char* name()const{return mode==Blue?"blue":mode==Adaptive?"adaptive":"all";}
    static Mode parse(const string& name){
        if(name=="adaptive")return Adaptive;
        if(name=="blue")return Blue;
        if(name=="all")return All;
        throw runtime_error("Evidence must be adaptive, blue or all.");
    }

    // Coplanar markers alone are insufficient. Require measured support in
    // several directions around the marker center and a distinct raised part.
    static bool supportedPlate(const Capture& scan){
        Coverage plane;plane.detectPlate(scan.world);
        if(!plane.plate||scan.frames.size()<4)return false;
        V u=cv::normalize(plane.normal.cross(V(0,1,0)));
        if(length(u)<.99)u=cv::normalize(plane.normal.cross(V(1,0,0)));
        V v=plane.normal.cross(u);
        double r2=0;
        for(auto p:scan.world){V d=p-plane.origin;r2=max(r2,d.dot(d));}
        int above=0,support=0,quadrants[4]={},on=0,raised=0;
        // Limit the work of this preflight to about 100k samples.
        int step=max(1,scan.samples/100000);
        for(auto& f:scan.frames){
            int na=0,ns=0;
            for(size_t j=0;j<f.xyz.size();j+=step){
                V d=f.pose(V(f.xyz[j]))-plane.origin;
                double h=d.dot(plane.normal);
                if(d.dot(d)-h*h>1.45*r2)continue;
                if(f.suppliesSupport()&&h>=-1.7&&h<=.75){
                    ns++;quadrants[int(d.dot(u)>0)+2*int(d.dot(v)>0)]++;
                }
                if(h>2.0)na++;
            }
            above+=na;support+=ns;on+=ns>0;raised+=na>0;
        }
        return above>=100&&support>=100&&on>=4&&raised>=4&&
               count_if(begin(quadrants),end(quadrants),[](int n){return n>=12;})>=3;
    }
    static bool stable(const Coverage::Cell& c){
        return c.fit2<=c.frames*.35f*.35f&&c.scatter<=c.frames*.33f*.33f;
    }
    static bool adjacent(const Coverage& map,const Coverage::Cell& c){
        if(!stable(c))return false;
        int blue=0,repeated=0;
        for(int z=-1;z<=1;z++)for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++){
            if(!(x||y||z))continue;
            auto it=map.index.find(Coverage::key(V(c.mean)+V(x,y,z)*Coverage::spacing));
            if(it==map.index.end())continue;
            auto &other=map.cells[it->second];
            P diff=other.mean-c.mean;
            if(diff.dot(diff)>1.05f*1.05f)continue;
            if(other.blue())blue++;
            if(other.frames>=2&&other.baseline&&stable(other))repeated++;
        }
        // Keep sparse boundary samples close to a verified surface. An
        // isolated stripe, however dense, cannot validate its own neighbors.
        return blue>=3||(c.frames>=2&&blue>=1)||(c.frames>=2&&c.baseline&&repeated>=2);
    }
    // A weak face can be sampled by several crossing stripes without
    // getting four views in every fine cell. Test its neighbors as an
    // independent local plane. A lone stripe or a single dense exposure
    // has neither two-dimensional support nor independent observations.
    static bool patch(const Coverage& map,const Coverage::Cell& c){
        if(!stable(c))return false;
        V mean{};M cov=M::zeros();
        int count=0,repeat=0,diverse=0;
        for(int z=-2;z<=2;z++)for(int y=-2;y<=2;y++)for(int x=-2;x<=2;x++){
            if(!(x||y||z))continue;
            auto it=map.index.find(Coverage::key(V(c.mean)+V(x,y,z)*Coverage::spacing));
            if(it==map.index.end())continue;
            const auto& other=map.cells[it->second];
            if(!stable(other))continue;
            V v=V(other.mean-c.mean);
            if(v.dot(v)>1.45*1.45)continue;
            count++;mean+=v;cov+=v*v.t();
            repeat+=other.frames>=2;
            diverse+=other.baseline||c.firstRay.dot(other.firstRay)<.999390827f;
        }
        if(count<6||repeat<2||(diverse<2&&(c.frames<2||repeat<4)))return false;
        mean*=1./count;cov=cov*(1./count)-mean*mean.t();
        M axes;V values;
        if(!cv::eigen(cov,values,axes)||values[1]<.05||values[2]>.32*values[1])return false;
        V n(axes(2,0),axes(2,1),axes(2,2));
        return abs(n.dot(mean))<.17;
    }
    // A specular reflection can itself be a clean, repeated plane. A
    // recovered patch must also be close to independently confirmed data.
    struct BlueIndex {
        static constexpr float reach=4.f;
        unordered_map<uint64_t,Cloud> bins;
        static uint64_t key(P p){
            return Coverage::key(V(p)*(Coverage::spacing/reach));
        }
        void build(const Coverage& map){
            for(auto& c:map.cells)if(c.blue())bins[key(c.mean)].push_back(c.mean);
        }
        bool supports(P p)const{
            int confirmed=0;
            for(int z=-1;z<=1;z++)for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++){
                auto b=bins.find(key(p+P(float(x),float(y),float(z))*reach));
                if(b==bins.end())continue;
                for(auto v:b->second){
                    P d=v-p;
                    if(d.dot(d)<=reach*reach&&++confirmed==3)return true;
                }
            }
            return false;
        }
    };
    struct Selection {
        Coverage map;
        vector<unsigned char> keep;
        vector<Pose> poses;
        size_t remote=0;
        // The plate footprint alone can't separate reflections that project
        // onto the part from high above it. Cluster the accepted cells in 3D
        // before sizing the fusion grid. Use observed area, not stripe density.
        // Only applies to the main-part crop on a single, dominant object.
        void isolate(){
            if(!map.plate||keep.size()<400)return;
            V x=cv::normalize(V(0,1,0).cross(map.normal));
            if(length(x)<.99)x=cv::normalize(V(1,0,0).cross(map.normal));
            V y=map.normal.cross(x);
            constexpr int width=100,slab=width*width;
            constexpr double pitch=1.5;
            vector<int> label(80*slab),bin(keep.size(),-1),occupied;
            int total=0;
            for(size_t i=0;i<keep.size();i++)if(keep[i]){
                V p=V(map.cells[i].mean)-map.origin;
                double u=x.dot(p),v=y.dot(p),h=map.normal.dot(p);
                // The footprint crop spans R64 and -2..96 mm. Leave a cell
                // around it, and padding for all flood-fill and halo accesses.
                if(u*u+v*v>66*66||h< -4||h>98)continue;
                int k=int(floor(u/pitch))+50+width*(int(floor(v/pitch))+50)
                      +slab*(int(floor(h/pitch))+8);
                if(!label[k]){label[k]=-1;occupied.push_back(k);}
                bin[i]=k;total++;
            }
            if(total<400)return;
            vector<int> queue,count(1);
            for(int start:occupied)if(label[start]<0){
                int id=int(count.size());count.push_back(0);
                queue.clear();queue.push_back(start);label[start]=id;
                for(size_t j=0;j<queue.size();j++){
                    int k=queue[j];
                    for(int z=-1;z<=1;z++)for(int b=-1;b<=1;b++)for(int a=-1;a<=1;a++){
                        int q=k+z*slab+b*width+a;
                        if(label[q]<0){label[q]=id;queue.push_back(q);}
                    }
                }
            }
            if(count.size()<3)return;
            for(int k:bin)if(k>=0)count[label[k]]++;
            int main=int(max_element(count.begin(),count.end())-count.begin());
            int biggest=count[main];
            if(biggest*4<total*3)return;
            // Keep the entire vertical extent under the highest supported
            // surface, including the unsampled side of a bore. A partial
            // turn can leave genuine lower features apparently far away
            // from any continuous wall. The footprint already handles XY.
            int ceiling=0;
            for(int k:occupied)if(label[k]==main)ceiling=max(ceiling,k/slab);
            int threshold=min(256,biggest/50);
            vector<unsigned char> protect(count.size());
            for(int k:occupied){
                int id=label[k];
                if(count[id]>threshold||protect[id])continue;
                if(k/slab<=ceiling+4){protect[id]=1;continue;}
                for(int z=-4;z<=4&&!protect[id];z++)for(int b=-4;b<=4&&!protect[id];b++)
                    for(int a=-4;a<=4;a++)if(count[label[k+z*slab+b*width+a]]>threshold){
                        protect[id]=1;break;
                    }
            }
            for(size_t i=0;i<bin.size();i++)if(bin[i]>=0){
                int id=label[bin[i]];
                if(count[id]<=threshold&&!protect[id])keep[i]=3;
            }
        }
        int accept(int frame,P sample){
            if(keep.empty())return 1;
            auto it=map.index.find(Coverage::key(poses[frame](V(sample))));
            if(it==map.index.end())return 0;
            int k=keep[it->second];
            if(k==3){remote++;return 0;}
            return k;
        }
    };
    void prepare(Selection& selection,const Capture& cap,bool cut,bool part=false){
        tested=verified=remoteSamples=0;applied=false;reason.clear();
        if(mode==All)return;
        auto& map=selection.map;
        if(cut||mode==Blue)map.detectPlate(cap.world);
        for(auto& f:cap.frames)map.add(f);
        if(map.limited||!map.blue||(mode==Adaptive&&map.blue<24)){
            reason=map.limited?"Coverage map full":map.missingFits?"Marker fit data unavailable":"Too few blue cells";
            if(mode==Blue)throw runtime_error(reason+". Get more angles or choose Adaptive.");
            return;
        }
        auto& keep=selection.keep;
        keep.resize(map.cells.size());
        BlueIndex anchors;
        if(mode==Adaptive)anchors.build(map);
        for(size_t i=0;i<keep.size();i++){
            auto& cell=map.cells[i];
            if(cell.blue())keep[i]=2;
            else if(mode==Adaptive&&(adjacent(map,cell)||
                    (anchors.supports(cell.mean)&&patch(map,cell))))keep[i]=1;
        }
        if(part)selection.isolate();
        // Use precisely the same rounded poses as the live coverage map,
        // before any rotation into the plate-aligned reconstruction grid.
        auto& poses=selection.poses;poses.reserve(cap.frames.size());
        for(auto& f:cap.frames){
            Pose p=f.pose;
            for(auto& a:p.R.val)a=double(float(a));
            for(auto& a:p.t.val)a=double(float(a));
            poses.push_back(p);
        }
        applied=true;
    }
    void filter(vector<cv::Vec4f>& hits,const Capture& cap,bool cut,bool part=false){
        Selection selection;
        prepare(selection,cap,cut,part);
        tested=hits.size();
        if(!applied)return;
        size_t n=0;
        for(auto h:hits){
            int k=selection.accept(int(h[3]),P(h[0],h[1],h[2]));
            if(!k)continue;
            verified+=k==2;hits[n++]=h;
        }
        remoteSamples=selection.remote;
        hits.resize(n);
        if(!n)throw runtime_error("No confirmed surface in this area. Try another angle or All returns.");
    }
};
