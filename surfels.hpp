// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "surface_detail.hpp"
// Reduce oversampling by averaging each spatial cell once. Estimate the
// tangent plane with a local eigensystem and orient it toward the cameras.
struct Surfels {
    struct Cell {
        P p{},eye{};
        int count=0;
        float reliability=0,precision=1;
    };
    struct Evidence {
        P sum{},eye{},first{};
        int frame=-1,hits=0,views=0;
        float weight=0,scatter=0;
        bool diverse=false;
        void finish(Cell& c,const vector<Frame>& frames){
            if(!hits)return;
            P p=sum*(1.f/hits),ray=cv::normalize(eye-p);
            if(!views)first=ray;
            else if(first.dot(ray)<.999390827f)diverse=true;
            double variance=frames[frame].hasFit?frames[frame].fitVariance():.32*.32;
            float w=float(1./(1+variance*9));
            if(weight){
                P delta=p-c.p*(1/weight);
                scatter+=w*weight/(weight+w)*delta.dot(delta);
            }
            c.p+=p*w;c.eye+=ray*w;weight+=w;views++;
            hits=0;sum=P{};
        }
    };
    vector<Cell> cells;
    SurfaceBins bins;
    int dx,dy,dz;
    float cell;
    void prepare(vector<cv::Vec4f>& samples,vector<cv::Vec4f>& poses,V lo,V hi,double pitch,
                 const vector<Frame>& frames,double strength,int method=0,bool refine=false,SurfaceDetail* detail=nullptr,
                 float stereoPivot=0){
        cell=float(max(.38,pitch*1.6));
        cv::Vec3i first;
        for(int i=0;i<3;i++){
            first[i]=int(floor(lo[i]/cell))-6;
            lo[i]=(first[i]+6)*double(cell);
        }
        auto size=[&](int k){return 13+int(ceil((hi[k]-lo[k])/cell));};
        dx=size(0);dy=size(1);dz=size(2);
        bins.reset(size_t(dx)*dy*dz);
        auto index=[&](P p){
            // Round first in a fixed reference, then subtract the brick
            // origin as integers. Float subtraction here can change bins.
            P d=p*(1.f/cell);
            return cvFloor(d[0])-first[0]+dx*(cvFloor(d[1])-first[1]+dy*(cvFloor(d[2])-first[2]));
        };
        vector<Evidence> votes;
        for(auto p:samples){
            int i=3*int(p[3]);p[3]=1;
            P x(poses[i].dot(p),poses[i+1].dot(p),poses[i+2].dot(p));
            P eye(poses[i][3],poses[i+1][3],poses[i+2][3]);
            // Orient volume samples around the stereo depth direction.
            // The effective pivot is typically several cm from the left
            // lens. Using the left lens alone can flip grazing normals.
            if(stereoPivot>0)eye+=P(poses[i][0],poses[i+1][0],poses[i+2][0])*stereoPivot;
            int &id=bins.insert(index(x));
            if(id<0){id=int(cells.size());cells.emplace_back();}
            auto &a=cells[id];a.count++;
            if(strength==0){a.p+=x;a.eye+=eye-x;continue;}
            if(votes.size()<cells.size())votes.emplace_back();
            auto &v=votes[id];
            if(v.frame!=i/3){
                v.finish(a,frames);
                v.frame=i/3;v.eye=eye;
            }
            v.hits++;v.sum+=x;
        }
        for(size_t j=0;j<cells.size();j++){
            auto &c=cells[j];c.reliability=min(1.f,c.count/4.f);
            if(strength>0){
                auto &v=votes[j];v.finish(c,frames);
                c.p*=1.f/v.weight;
                // A dense sheet often leaves a sparse tail in the next
                // cell. Track its population for plane and vertex fitting.
                // Cap population at four times the number of frames so
                // repeated pixels from one stripe have limited influence.
                c.precision=clamp(sqrt(v.weight*min(c.count,4*v.views))/6.f,.25f,32.f);
                // Confidence is a soft weight. One stripe provides a weak
                // observation even when many of its pixels hit this cell.
                float evidence=min(1.f,v.weight/3.f)*(v.diverse?1.f:.65f);
                if(method==3){
                    // Keep a baseline for sparse edges. Give extra weight to
                    // independent views with consistent centroids and good
                    // registration. Count one observation per frame, even
                    // when a bright stripe contributes many adjacent pixels.
                    float agreement=clamp(1.f-v.scatter/(v.weight*cell*cell),0.f,1.f);
                    float quality=evidence*agreement;
                    c.reliability*=float(1+strength*(1.5*quality-.35));
                }else c.reliability=float((1-strength)*c.reliability+strength*evidence);
            }else c.p*=1.f/c.count;
            c.eye=cv::normalize(c.eye);
        }
        vector<Evidence>().swap(votes);
        samples.clear();poses.clear();
        float radius=cell*3.f;
        vector<P> normals(cells.size());
        vector<float> offsets(cells.size()),trust(cells.size());
        cv::parallel_for_(cv::Range(0,int(cells.size())),[&](cv::Range range){
            for(int j=range.start;j<range.end;j++){
                auto &a=cells[j];int baseId=index(a.p);
                V center{};M cov=M::zeros();double sum=0;
                int count=0;
                for(int z=-3;z<=3;z++)for(int y=-3;y<=3;y++)for(int x=-3;x<=3;x++){
                    int id=bins[baseId+x+dx*(y+dy*z)];
                    if(id<0)continue;
                    auto &b=cells[id];
                    V d=V(b.p-a.p);
                    double w=1-d.dot(d)/(radius*radius);
                    if(w<=0)continue;
                    w*=b.reliability;
                    center+=w*d;cov+=w*(d*d.t());sum+=w;count++;
                }
                if(count<7||sum<2.5)continue;
                center*=1/sum;cov=cov*(1/sum)-center*center.t();
                V vals;M basis;
                if(!cv::eigen(cov,vals,basis)||vals[1]<cell*cell*.12||vals[2]>.6*vals[1])continue;
                P n(float(basis(2,0)),float(basis(2,1)),float(basis(2,2)));
                if(n.dot(a.eye)<0)n=-n;
                if(n.dot(a.eye)<.12)continue;
                normals[j]=n;
                offsets[j]=.65f*n.dot(P(center));
                trust[j]=a.reliability;
                if(method==1||method==2){
                    // Refit along the normal using a bounded residual. Cells
                    // facing the camera carry more information about depth
                    // than grazing returns on a silhouette or hole wall.
                    float delta=n.dot(P(center)),total=0,weighted=0;
                    for(int z=-3;z<=3;z++)for(int y=-3;y<=3;y++)for(int x=-3;x<=3;x++){
                        int id=bins[baseId+x+dx*(y+dy*z)];
                        if(id<0)continue;
                        auto &b=cells[id];P d=b.p-a.p;
                        float w=1-d.dot(d)/(radius*radius);
                        if(w<=0)continue;
                        float projection=n.dot(d),r=(projection-delta)/(.7f*cell);
                        float cosine=max(0.f,n.dot(b.eye));
                        w*=b.reliability*(.15f+.85f*cosine*cosine)/(1+r*r);
                        total+=w;weighted+=w*projection;
                    }
                    if(total>.2f)offsets[j]=weighted/total;
                    if(method==2)trust[j]*=.55f+.45f*n.dot(a.eye);
                }
            }
        });
        if(detail&&detail->enabled){
            detail->sites.resize(cells.size());
            for(size_t i=0;i<cells.size();i++)detail->sites[i]={cells[i].p,normals[i],trust[i],cells[i].precision};
            detail->first=first;detail->spacing=cell;detail->dx=dx;detail->dy=dy;detail->dz=dz;
        }
        if(refine){
            // A symmetric point-to-plane residual is zero on an ideal
            // cylinder, even between different points around its rim.
            // Avoid averaging across corners, steps or opposite walls.
            vector<P> adjusted(normals.size());
            vector<float> shifts(normals.size());
            const float range2=4.4f*4.4f*cell*cell;
            cv::parallel_for_(cv::Range(0,int(cells.size())),[&](cv::Range span){
                for(int i=span.start;i<span.end;i++){
                    if(!trust[i])continue;
                    const auto& a=cells[i];P n=normals[i];
                    int at=index(a.p);P p=a.p+n*offsets[i];
                    float sum=0,residual=0,mass=0,weighted=0,angle=0;
                    P normal{};
                    for(int z=-4;z<=4;z++)for(int y=-4;y<=4;y++)for(int x=-4;x<=4;x++){
                        int k=bins[at+x+dx*(y+dy*z)];
                        if(k<0||!trust[k])continue;
                        P m=normals[k];float cosine=n.dot(m);
                        if(cosine<.86f)continue;
                        P d=cells[k].p+m*offsets[k]-p;
                        float spatial=1-d.dot(d)/range2;
                        if(spatial<=0)continue;
                        float r=.5f*d.dot(n+m),q=r/(cell*.52f);
                        if(fabs(q)>1.65f)continue;
                        float w=trust[k]*spatial*spatial*(cosine-.86f)/(1+q*q);
                        sum+=w;residual+=w*r;normal+=w*m;
                        float hit=.5f*(cells[k].p-a.p).dot(n+m);
                        if(abs(hit)>.32f)continue;
                        float weight=w*cells[k].precision;
                        mass+=weight;weighted+=weight*hit;
                        angle+=weight*(1.f-cosine);
                    }
                    adjusted[i]=n;shifts[i]=offsets[i];
                    if(sum>.32f){
                        shifts[i]+=.78f*clamp(residual/sum,-.12f,.12f);
                        adjusted[i]=cv::normalize(n*.35f+normal*(.65f/sum));
                        // On dense smooth patches move the local plane
                        // toward the observed surface before volume fusion.
                        if(mass>sum){
                            float support=clamp(mass/sum-1.f,0.f,1.f);
                            float flat=clamp(1.3f-60.f*angle/mass,0.f,1.f);
                            shifts[i]+=support*flat*clamp(weighted/mass-shifts[i],-.12f,.12f);
                        }
                    }
                }
            });
            for(size_t i=0;i<cells.size();i++)cells[i].p+=normals[i]*shifts[i];
            normals.swap(adjusted);
            fill(offsets.begin(),offsets.end(),0.f);
        }
        for(int i=0;i<int(cells.size());i++){
            auto &a=cells[i];P n=normals[i];
            if(n.dot(n)<.5)continue;
            P x=a.p+n*offsets[i];
            samples.emplace_back(x[0],x[1],x[2],trust[i]);
            poses.emplace_back(n[0],n[1],n[2],0.f);
        }
        if(samples.empty())throw runtime_error("Insufficient surface support. Use raw fusion.");
        if(detail&&detail->enabled)detail->bins=move(bins);
    }
};
