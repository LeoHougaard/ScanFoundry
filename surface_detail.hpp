// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"
#include "relief.hpp"

// Local, robust projection against the original oriented measurement cells.
// A symmetric distance cancels the chord error on a circular arc. A normal
// gate keeps opposite walls and dissimilar faces out of the same fit.
struct SurfaceDetail {
    struct Site {P position,normal;float trust,mass;};
    vector<int> bins;
    vector<Site> sites;
    cv::Vec3i first{};
    float spacing=0;
    int dx=0,dy=0,dz=0;
    bool enabled=false;
    int adjusted=0;
    double largest=0;
    using Faces=vector<cv::Vec3i>;
    void project(Cloud& vertices,const Faces& faces,const M& grid,V origin,optical::RangeFit* ranges=nullptr){
        if(!enabled||sites.empty()||vertices.empty())return;
        const size_t size=vertices.size();
        Cloud normals(size),change(size),response(ranges?size:0);
        vector<optical::LocalRelief::Offset> local(ranges?size:0);
        for(auto f:faces){
            P a=vertices[f[0]];
            P n=(vertices[f[1]]-a).cross(vertices[f[2]]-a);
            for(int i:f.val)normals[i]+=n;
        }
        const float radius=min(1.75f,4.2f*spacing);
        const float inv=1.f/(radius*radius);
        const int reach=int(ceil(radius/spacing));
        atomic<int> confirmed{0};
        cv::parallel_for_(cv::Range(0,int(size)),[&](cv::Range span){
            optical::RangeFit::Cache cache(ranges?ranges->views:0);
            optical::LocalRelief relief(ranges?ranges->views:0);
            int checked=0;
            for(int i=span.start;i<span.end;i++){
                P p=P(grid*(V(vertices[i])-origin)),n=P(grid*V(cv::normalize(normals[i])));
                if(n.dot(n)<.99f)continue;
                P cell=p*(1.f/spacing);
                int a=cvFloor(cell[0])-first[0],b=cvFloor(cell[1])-first[1],c=cvFloor(cell[2])-first[2];
                float sum=0,err=0,weighted=0,mass=0,angle=0,uMean=0,u2=0,ur=0;
                for(int z=max(c-reach,0);z<=min(c+reach,dz-1);z++)
                for(int y=max(b-reach,0);y<=min(b+reach,dy-1);y++){
                    int index=dx*(y+z*dy);
                    for(int x=max(a-reach,0);x<=min(a+reach,dx-1);x++){
                        int id=bins[index+x];if(id<0)continue;
                        auto& s=sites[id];
                        P d=s.position-p;
                        float spatial=1.f-inv*d.dot(d);
                        if(spatial<=0||s.trust==0)continue;
                        float cosine=n.dot(s.normal);
                        if(cosine<.79f)continue;
                        float r=d.dot(n+s.normal)/(1.f+cosine);
                        if(abs(r)>.25f)continue;
                        float q=r/.135f;
                        float w=s.trust*spatial*spatial*(cosine-.79f)/(1+q*q);
                        sum+=w;err+=w*r;
                        angle+=w*(1.f-cosine);
                        float wt=w*s.mass,u=1.f-spatial;
                        mass+=wt;weighted+=wt*r;
                        uMean+=wt*u;u2+=wt*u*u;ur+=wt*u*r;
                    }
                }
                if(sum<.22f)continue;
                // Rebalance two sides of the same measured sheet. On
                // sparse or strongly curved patches keep per-cell weights
                // so a dense adjoining face cannot pull a fine feature.
                float supported=clamp(mass/sum-.75f,0.f,1.f);
                float flat=clamp(1.25f-40.f*angle/sum,0.f,1.f);
                float residual=err/sum;
                residual+=supported*flat*(weighted/mass-residual);
                // For dense patches use a regularized center estimate to
                // preserve low-relief details. Sparse cells keep the mean.
                if(mass>sum&&sum>1.1f){
                    float u=uMean/mass;
                    float slope=(ur-u*weighted)/(u2-u*uMean+.015f*mass);
                    float center=clamp(2.f-4.f*u,0.f,1.f);
                    residual-=center*supported*clamp(slope*u,-.035f,.035f);
                }
                float offset=.90f*residual*min(1.f,sum/.66f);
                if(ranges){
                    if(relief.estimate(*ranges,p,n,local[i],response[i])){
                        if(local[i].weight<1.f){
                            P fallback{};
                            ranges->vertex(p,n,cache,offset,offset,fallback);
                        }
                        checked++;
                    }else if(ranges->vertex(p,n,cache,offset,offset,response[i]))checked++;
                }
                change[i]=P(grid.t()*V(n))*clamp(offset,-.095f,.095f);
            }
            confirmed+=checked;
        });
        if(ranges){
            ranges->verifiedVertices=confirmed.load();
            // Estimate how consistently independent subsets see small
            // features in a local neighborhood. Only the reliability of
            // the narrow optical estimate is pooled. Never share a depth
            // across adjacent vertices, edges or disconnected components.
            vector<cv::Vec2f> moments(size),next(size);
            vector<int> degree(size,1);
            for(size_t i=0;i<size;i++)moments[i]={response[i][1],response[i][2]};
            for(auto f:faces)for(int i:f.val)degree[i]+=3;
            for(int pass=0;pass<14;pass++){
                next=moments;
                for(auto f:faces){
                    auto sum=moments[f[0]]+moments[f[1]]+moments[f[2]];
                    for(int i:f.val)next[i]+=sum;
                }
                for(size_t i=0;i<size;i++)moments[i]=next[i]*(1.f/degree[i]);
            }
            for(size_t i=0;i<size;i++){
                auto& fit=local[i];
                if(fit.weight){
                    float match=moments[i][0]/(moments[i][1]+.000015f);
                    float fine=fit.support*clamp((match-.25f)/.45f,0.f,1.f);
                    float mid=.65f*clamp((match-.04f)/.32f,0.f,1.f);
                    float proposal=fit.broad+mid*(1-fine)*fit.middle+fine*fit.narrow;
                    P n=cv::normalize(normals[i]);
                    float old=change[i].dot(n);
                    change[i]=n*clamp(old+fit.weight*(proposal-old),-.095f,.095f);
                    ranges->localVertices++;
                    ranges->fineVertices+=fit.weight*fine>.5f;
                    continue;
                }
                if(!response[i][0])continue;
                float trust=clamp(2.f*moments[i][0]/(moments[i][1]+.00012f)-.38f,.03f,1.f);
                P n=cv::normalize(normals[i]);
                change[i]=n*clamp(change[i].dot(n)+trust*response[i][0],-.095f,.095f);
            }
        }
        // Keep adjustments continuous across short edges. Never add any
        // components, cap missing surfaces, flip faces or change the scale.
        vector<P> smoothed(size);vector<int> count(size);
        for(auto f:faces){
            P d=change[f[0]]+change[f[1]]+change[f[2]];
            for(int i:f.val){smoothed[i]+=d;count[i]++;}
        }
        for(size_t i=0;i<size;i++)if(count[i])change[i]=smoothed[i]*(.25f/count[i])+change[i]*.25f;
        // Record the incident triangles once. A constraint on a short
        // edge can propagate through a whole strip of skinny triangles.
        // Recheck only its neighbors, using exported float coordinates.
        vector<int> offset(size+1),incident(faces.size()*3);
        for(size_t i=0;i<size;i++)offset[i+1]=offset[i]+count[i];
        for(int i=0;i<int(faces.size());i++)for(int j:faces[i].val)
            incident[offset[j]+(--count[j])]=i;
        vector<int> pending;
        vector<uchar> queued(faces.size());
        auto constrain=[&](int index){
            auto f=faces[index];
            auto cross=[&](bool move){
                auto at=[&](int j){int v=f[j];return move?vertices[v]+change[v]:vertices[v];};
                return (at(1)-at(0)).cross(at(2)-at(0));
            };
            P a=cross(false),b=cross(true);
            if(a==b||(a.dot(b)>.94f*sqrt(a.dot(a)*b.dot(b))&&b.dot(b)>.25f*a.dot(a)))return;
            // A common translation cannot flip a triangle. Reducing all
            // three displacements toward zero creates pits in a supported
            // patch when just one short edge is too steep. Retain the mean
            // translation and limit the differences, with a safety margin
            // below tan(acos(.94)). Keep pinned vertices fixed.
            P shared{};
            if(change[f[0]]!=P{}&&change[f[1]]!=P{}&&change[f[2]]!=P{})
                shared=(change[f[0]]+change[f[1]]+change[f[2]])*(1.f/3.f);
            float factor=.35f;
            if(shared!=P{}&&a.dot(b)>.51f*a.dot(a)){
                P tilt=a.cross(b);
                factor=min(.82f,.35f*a.dot(b)/sqrtf(max(1.e-20f,tilt.dot(tilt))));
            }
            for(int j:f.val){
                if(change[j]==P{})continue;
                // Each vertex has a finite retry budget. Pin it to the
                // original surface if a degenerate strip fails to settle.
                change[j]=++count[j]<64?shared+(change[j]-shared)*factor:P{};
                for(int k=offset[j];k<offset[j+1];k++){
                    int i=incident[k];
                    if(!queued[i]){pending.push_back(i);queued[i]=1;}
                }
            }
        };
        for(int i=0;i<int(faces.size());i++)constrain(i);
        while(!pending.empty()){
            int i=pending.back();pending.pop_back();queued[i]=0;constrain(i);
        }
        for(size_t i=0;i<size;i++){
            double delta=length(V((vertices[i]+change[i])-vertices[i]));
            if(!delta)continue;
            vertices[i]+=change[i];
            largest=max(largest,delta);adjusted++;
        }
        vector<Site>().swap(sites);vector<int>().swap(bins);
    }
};
