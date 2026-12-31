// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "mesh_evidence.hpp"
#include "depth_fit.hpp"

// A reversible mask for inspecting a single object on a flat marker
// plate. The full history stays available for reconstruction and checks.
struct PartFocus {
    V origin{},x{},y{},n{};
    cv::Mat mask;
    bool automatic=false;
    cv::Point bin(V p)const{
        auto d=p-origin;
        if(n.dot(d)>96)return {-1,-1};
        double u=x.dot(d),v=y.dot(d);
        if(u*u+v*v>64*64)return {-1,-1};
        return {int((u+70)/1.5),int((v+70)/1.5)};
    }
    bool contains(V p)const{
        if(mask.empty())return true;
        auto ij=bin(p);return ij.x>=0&&mask.at<uchar>(ij);
    }
    void detect(const Coverage& c,bool small=false){
        *this=PartFocus{};
        if(!c.plate||c.cells.size()<250)return;
        n=c.normal;origin=c.origin;
        x=cv::normalize(V(0,1,0).cross(n));
        if(length(x)<.99)x=cv::normalize(V(1,0,0).cross(n));
        y=n.cross(x);
        cv::Mat density=cv::Mat::zeros(96,96,CV_32S),labels;
        size_t total=0;
        for(const auto& cell:c.cells){
            auto ij=bin(V(cell.mean));total+=cell.frames;
            if(ij.x>=0)density.at<int>(ij)+=cell.frames;
        }
        auto count=cv::connectedComponents(density>=6,labels);
        if(count<2)return;
        vector<int> votes(count);
        for(int j=0;j<density.rows;j++)for(int i=0;i<density.cols;i++)
            votes[labels.at<int>(j,i)]+=density.at<int>(j,i);
        int best=int(max_element(votes.begin()+1,votes.end())-votes.begin());
        if(votes[best]<500||cv::countNonZero(labels==best)<16)return;
        cv::dilate(labels==best,mask,cv::Mat());
        automatic=votes[best]>=total*(small?.67:.93);
    }
};

// Build a separate point product. Do not decimate the history used to
// estimate coverage, align the part, measure dimensions or build triangles.
struct SpacedCloud {
    Cloud xyz;
    MeshEvidence evidence;
    double distance=.50;
    bool plate=false;
    int eligible=0,weakSites=0;
    fs::path file;
    struct Site {
        V sum{};
        P point{};
        int count=0,views=0,last=-1,checked=0,lastCheck=-1;
        double mass=0;
        bool chosen=false;
    };
    static uint64_t key(int64_t x,int64_t y,int64_t z){
        return ((x&2097151ULL)<<42)|((y&2097151ULL)<<21)|(z&2097151ULL);
    }
    struct Measurements {
        vector<cv::Vec4f> samples,poses;
        vector<int> rows;
        V world(int j,const Capture& cap,bool corrected)const{
            auto h=samples[j];int i=int(h[3]);
            if(!corrected)return cap.frames[i].pose({h[0],h[1],h[2]});
            h[3]=1;i*=3;
            return {poses[i].dot(h),poses[i+1].dot(h),poses[i+2].dot(h)};
        }
    };
    optical::Reconstruction depth;
    // Select using recorded coordinates, just as in the live coverage map.
    // The optional row IDs let an offline check compare exactly the same
    // returns before and after depth fusion, without any spatial resampling.
    void prepare(Measurements& hits,const Capture& scan,bool keepPlate,const PartFocus* focus,
                 MeshEvidence::Mode mode,bool recorded,bool journal=false){
        depth=optical::Reconstruction{};
        depth.enabled=!recorded&&mode!=MeshEvidence::All;
        eligible=0;
        Coverage plane;
        if(!keepPlate)plane.detectPlate(scan.world);
        plate=plane.plate;
        evidence.mode=mode;
        V lo=V::all(1.e6),hi=-lo;
        {
            MeshEvidence::Selection selection;
            evidence.prepare(selection,scan,plate,focus&&!focus->mask.empty());
            if(keepPlate&&selection.map.plate)
                throw runtime_error("Blue coverage excludes the marker plate. Choose Adaptive or All returns.");
            int source=-1;
            for(int frame=0;frame<int(scan.frames.size());frame++){
                auto& f=scan.frames[frame];
                for(int j=0;j<3;j++)
                    hits.poses.emplace_back(float(f.pose.R(j,0)),float(f.pose.R(j,1)),float(f.pose.R(j,2)),float(f.pose.t[j]));
                for(P p:f.xyz){
                    source++;
                    V q=f.pose(V(p));
                    if(plate&&(q-plane.origin).dot(plane.normal)<(f.flipped?-2.:1.))continue;
                    if(focus&&!focus->contains(q))continue;
                    evidence.tested++;
                    int accepted=selection.accept(frame,p);
                    if(!accepted)continue;
                    evidence.verified+=accepted==2;
                    hits.samples.emplace_back(p[0],p[1],p[2],float(frame));
                    if(journal)hits.rows.push_back(source);
                    for(int j=0;j<3;j++){lo[j]=min(lo[j],q[j]);hi[j]=max(hi[j],q[j]);}
                }
            }
            evidence.remoteSamples=selection.remote;
        }
        eligible=int(hits.samples.size());
        if(!eligible&&evidence.applied)throw runtime_error("No supported points in this area. Try All returns.");
        if(!eligible)throw runtime_error("No points above the plate. Try keeping the plate.");
        depth.cameras(hits.samples,hits.poses,scan,M::eye(),{},lo,hi,appDir);
        depth.depths(hits.samples,hits.poses,scan);
    }
    void build(const Capture& scan,double spacing,bool keepPlate=false,const PartFocus* focus=nullptr,
               MeshEvidence::Mode mode=MeshEvidence::Adaptive,bool recorded=false){
        if(!(spacing>=.05&&spacing<=2.))throw runtime_error("Choose a point distance from 0.05 to 2 mm.");
        distance=spacing;weakSites=0;xyz.clear();file.clear();
        unordered_map<uint64_t,Site> grid;
        grid.reserve(min(scan.samples,240000));
        {
            Measurements hits;
            prepare(hits,scan,keepPlate,focus,mode,recorded);
            for(int j=0;j<eligible;j++){
                double w=depth.ranges.adjusted?depth.ranges.weights[j]:1.;
                if(w<=0)continue;
                V q=hits.world(j,scan,depth.aligned);
                int frame=int(hits.samples[j][3]);
                V t=q/spacing;
                auto& s=grid[key(int64_t(floor(t[0])),int64_t(floor(t[1])),int64_t(floor(t[2])))];
                if(s.last!=frame){s.last=frame;s.views++;}
                if(depth.ranges.adjusted&&s.lastCheck!=frame&&depth.ranges.optics[j].pivot<0){
                    s.lastCheck=frame;s.checked++;
                }
                s.sum+=q*w;s.mass+=w;s.count++;
            }
            depth.release();
        }
        vector<decltype(grid)::value_type*> order;order.reserve(grid.size());
        for(auto& entry:grid){
            auto& s=entry.second;s.point=P(s.sum*(1./s.mass));
            order.push_back(&entry);
        }
        // Prefer independently repeated observations. A stable tie break
        // keeps the result identical across runs and hash table layouts.
        sort(order.begin(),order.end(),[](auto a,auto b){
            if(a->second.checked!=b->second.checked)return a->second.checked>b->second.checked;
            if(a->second.views!=b->second.views)return a->second.views>b->second.views;
            if(a->second.count!=b->second.count)return a->second.count>b->second.count;
            return a->first<b->first;
        });
        double limit=spacing*spacing;
        xyz.reserve(order.size());
        for(auto e:order){
            auto& s=e->second;
            int64_t x=e->first>>42,y=(e->first>>21)&2097151,z=e->first&2097151;
            // At coarse spacing a weak outlier can be the only sample
            // left in its cell. Give an already chosen, well-observed
            // neighbor more clearance. Scale the threshold with cell area
            // and keep the normal spacing where all observations are sparse.
            double support=min(1.,limit/.16);
            bool weak=depth.ranges.adjusted&&s.mass<2.4*support&&s.views<3;
            int reach=weak?2:1;
            bool crowded=false,competing=false;
            for(int i=-reach;i<=reach&&!crowded;i++)
            for(int j=-reach;j<=reach&&!crowded;j++)for(int k=-reach;k<=reach;k++){
                auto it=grid.find(key(x+i,y+j,z+k));
                if(it==grid.end()||!it->second.chosen)continue;
                V v=V(it->second.point)-V(s.point);
                double d=v.dot(v);
                if(d<limit){crowded=true;break;}
                const auto& nearSite=it->second;
                if(weak&&nearSite.checked>=3&&nearSite.mass>=max(3.,s.mass*3.)&&d<limit*2.56)
                    competing=true;
            }
            if(!crowded&&competing)weakSites++;
            else if(!crowded){s.chosen=true;xyz.push_back(s.point);}
        }
    }
    void write(const Capture& scan,const fs::path& folder,StorageUse use=StorageUse::Agent){
        if(xyz.empty()||scan.base.empty())throw runtime_error("Save the scan first.");
        ensureSpace(folder,xyz.size()*sizeof(P)+4096,use);
        auto dst=folder/(scan.base.filename().string()+"_points_"+stamp().substr(15)+".ply");
        auto temp=dst;temp+=L".partial";
        if(fs::exists(dst)||fs::exists(temp))throw runtime_error("Point export name in use. Try saving again.");
        try{
            ofstream out(temp,ios::binary);out.exceptions(ios::failbit|ios::badbit);
            out<<"ply\nformat binary_little_endian 1.0\ncomment INSPIRE 2 mm\nelement vertex "<<xyz.size()
               <<"\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
            out.write((char*)xyz.data(),sizeof(P)*xyz.size());out.close();
            fs::rename(temp,dst);file=dst;
        }catch(...){error_code ec;fs::remove(temp,ec);throw;}
    }
};
