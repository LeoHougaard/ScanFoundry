// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "pass_refine.hpp"
#include "marker_bundle.hpp"

// A small rigid adjustment on top of marker tracking. Each view casts one
// vote per half-mm cell. Position within that cell is compared with OTHER
// frames only. Hold out spatial regions before fitting, including their
// contributions to the normals. The NPZ and the marker solution stay intact.
struct FrameFit {
    bool enabled=false,applied=false;
    int adjusted=0,checked=0,regions=0;
    double before=0,after=0,tail0=0,tail1=0,maxMove=0;
    string method="recorded";
    int markerFrames=0;
    string reason="Off";
    string json()const{
        ostringstream s;
        s<<"{\"requested\":"<<(enabled?"true":"false")<<",\"applied\":"<<(applied?"true":"false")
         <<",\"reason\":"<<quoted(reason)<<",\"frames\":"<<(applied?adjusted:0)
         <<",\"method\":"<<quoted(method)<<",\"marker_candidates\":"<<markerFrames
         <<",\"check_sites\":"<<checked<<",\"check_regions\":"<<regions;
        if(checked)s<<",\"median_mm\":["<<before<<","<<after<<"],\"p90_mm\":["<<tail0<<","<<tail1<<"]"
                    <<",\"max_bound_mm\":"<<maxMove;
        s<<"}";
        return s.str();
    }

    struct Cell {
        V p{};
        P normal{};
        int count=0,last=-1,bin=0;
        unsigned tile=0;
        bool reserved()const{return (tile>>30)==0;}
    };
    struct Vote {P p{};int cell,frame,count;};
    using Row=passfit::Vec6;
    using Hessian=passfit::Mat6;
    struct Fit {
        Hessian A=Hessian::zeros();
        Row b{};
        int count=0;
        double weight=0;
        V angle{},shift{};
        bool valid=false;
    };
    static unsigned region(P p){
        // Hash 6 mm spatial blocks. Keep every vote for a given cell on
        // the same side of the partition, including later visits.
        unsigned key=0;
        for(float x:p.val)key=key*2048u+unsigned(int(floor(x/6.))+1024);
        return key*2654435761u;
    }
    void optimize(const vector<cv::Vec4f>& samples,vector<cv::Vec4f>& poses,
                  const Capture& scan,V lo,V hi,const M& grid,V gridOrigin,const vector<Pose>* cameras=nullptr){
        if(!enabled)return;
        const auto& frames=scan.frames;
        reason="Insufficient overlap between frames";
        if(frames.size()<24||samples.size()<7000)return;
        constexpr double step=.50;
        V corner;
        for(int i=0;i<3;i++)corner[i]=floor(lo[i]/step)*step;
        const V origin=corner-V::all(4*step);
        int dx=int(ceil((hi[0]-corner[0])/step))+10,dy=int(ceil((hi[1]-corner[1])/step))+10;
        int dz=int(ceil((hi[2]-corner[2])/step))+10;
        size_t total=size_t(dx)*dy*dz;
        if(total>18000000){reason="Surface outside the small-part volume";return;}
        vector<int> bins(total,-1);
        vector<Cell> cells;
        vector<Vote> votes;votes.reserve(min<size_t>(samples.size(),2000000));
        for(auto h:samples){
            int f=int(h[3]),a=f*3;h[3]=1;
            P p(poses[a].dot(h),poses[a+1].dot(h),poses[a+2].dot(h));
            V q=(V(p)-origin)/step;
            int bin=int(q[0])+dx*(int(q[1])+dy*int(q[2]));
            auto& id=bins[bin];
            if(id<0){
                if(cells.size()>=800000){reason="Too many occupied cells";return;}
                id=int(cells.size());cells.emplace_back();cells.back().bin=bin;
            }
            Cell& c=cells[id];
            if(c.last<0||votes[c.last].frame!=f){
                if(votes.size()>=4000000){reason="Too many frame observations";return;}
                c.last=int(votes.size());votes.push_back({p,id,f,1});
            }else{
                Vote& m=votes[c.last];m.p+=p;m.count++;
            }
        }
        for(auto& m:votes){
            m.p*=1.f/m.count;
            Cell& c=cells[m.cell];c.p+=V(m.p);c.count++;
        }
        for(auto& c:cells){c.p*=1./c.count;c.tile=region(P(c.p));}
        V pivot=(hi+lo)*.5;
        double radius=length(hi-lo)*.5;
        if(radius<4)return;
        double lever=clamp(radius*.60,16.,50.);
        cv::parallel_for_(cv::Range(0,int(cells.size())),[&](cv::Range r){
            for(int i=r.start;i<r.end;i++){
                Cell& c=cells[i];if(c.count<3)continue;
                V m{};M cov=M::zeros();double sum=0;
                for(int z=-3;z<=3;z++)for(int y=-3;y<=3;y++)for(int x=-3;x<=3;x++){
                    int j=bins[c.bin+x+dx*(y+dy*z)];
                    if(j<0)continue;
                    auto &b=cells[j];if(b.reserved()!=c.reserved())continue;
                    V d=V(b.p-c.p);double w=1-d.dot(d)/(1.24*1.24);
                    if(w<=0)continue;
                    w*=min(1.,.5*b.count);
                    sum+=w;m+=d*w;cov+=d*d.t()*w;
                }
                if(sum<4.)continue;
                m*=1./sum;cov=cov*(1./sum)-m*m.t();
                V val;M basis;
                if(!cv::eigen(cov,val,basis)||val[1]<.045||val[2]>.24*val[1])continue;
                c.normal=P(float(basis(2,0)),float(basis(2,1)),float(basis(2,2)));
            }
        });
        vector<Fit> fits(frames.size());
        for(auto& m:votes){
            const auto& c=cells[m.cell];
            if(c.reserved()||c.normal.dot(c.normal)<.5)continue;
            V n(c.normal),p(m.p);
            double err=n.dot(V(c.p)-p)*c.count/(c.count-1);
            if(abs(err)>.38)continue;
            double s=err/.19;
            double w=(1.-1./c.count)/(1+s*s);
            V g=(p-pivot).cross(n)*(1./lever);
            Row j(g[0],g[1],g[2],n[0],n[1],n[2]);
            auto& fit=fits[m.frame];
            fit.A+=j*j.t()*w;fit.b+=j*(err*w);fit.count++;fit.weight+=w;
        }
        MarkerBundle markers;
        // A validated stereo solution already includes the marker evidence.
        // In that case estimate only the residual inter-frame motion.
        bool haveMarkers=!cameras&&markers.propose(scan,grid,gridOrigin,pivot,radius);
        if(haveMarkers)markerFrames=markers.moved;

        // Evaluate every proposal against exactly the same observations.
        // Never rematch points or drop ones that moved away from the surface.
        set<unsigned> blocks;
        vector<double> raw;
        for(auto& m:votes){
            auto& c=cells[m.cell];
            if(!c.reserved()||c.normal.dot(c.normal)<.5)continue;
            blocks.insert(c.tile);
            raw.push_back(abs(V(c.normal).dot(c.p-V(m.p)))*c.count/(c.count-1));
        }
        regions=int(blocks.size());
        if(regions<6||raw.size()<450)return;
        checked=int(raw.size());
        before=after=passfit::percentile(raw,.5);tail0=tail1=passfit::percentile(raw,.9);
        vector<Pose> winner;
        auto compare=[&](const vector<Pose>& candidate,const char *name,int changed,double bound){
            if(changed<18)return;
            vector<V> sums(cells.size());
            for(auto& m:votes)if(cells[m.cell].reserved())
                sums[m.cell]+=candidate[m.frame](V(m.p));
            vector<double> residuals;residuals.reserve(raw.size());
            for(auto& m:votes){
                auto& c=cells[m.cell];
                if(!c.reserved()||c.normal.dot(c.normal)<.5)continue;
                V error=sums[m.cell]*(1./c.count)-candidate[m.frame](V(m.p));
                residuals.push_back(abs(V(c.normal).dot(error))*c.count/(c.count-1));
            }
            double mid=passfit::percentile(residuals,.5),tail=passfit::percentile(residuals,.9);
            if(mid+.001>=before*.98||tail>tail0||mid+.5*tail>=after+.5*tail1)return;
            method=name;winner=candidate;after=mid;tail1=tail;adjusted=changed;maxMove=bound;
        };
        if(haveMarkers)compare(markers.corrections,"markers",markers.moved,markers.bound);
        // Fit to surfaces with two alternative priors. The original poses
        // and the robust marker solution are separate hypotheses. In poorly
        // constrained directions the prior dominates the normal equations.
        for(int joint=0;joint<=int(haveMarkers);joint++){
            for(int i=0;i<int(fits.size());i++){
                auto& f=fits[i];f.valid=false;
                if(f.count<28||f.weight<12||!frames[i].hasFit)continue;
                double prior=clamp(.11/(.05+sqrt(frames[i].fitVariance())),.55,1.6);
                double damping=max(4.,f.weight*.058*prior);
                Row delta,rhs=f.b;
                if(joint){
                    const Pose& q=markers.corrections[i];
                    const M& r=q.R;
                    V v=.5*lever*V(r(2,1)-r(1,2),r(0,2)-r(2,0),r(1,0)-r(0,1));
                    V t=q(pivot)-pivot;
                    rhs+=Row(v[0],v[1],v[2],t[0],t[1],t[2])*damping;
                }
                if(!cv::solve(f.A+Hessian::eye()*damping,rhs,delta,cv::DECOMP_CHOLESKY))continue;
                f.angle=V(delta[0],delta[1],delta[2])*(1./lever);
                f.shift=V(delta[3],delta[4],delta[5]);
                f.valid=length(f.shift)+radius*length(f.angle)<.55;
            }
            vector<Pose> candidate(fits.size());
            int moved=0;double extent=0;
            for(int i=0;i<int(fits.size());i++){
                auto& f=fits[i];if(!f.valid)continue;
                // Limit persistent one-sided pose bias for parallel faces.
                V meanAngle{},meanShift{};double sum=0;
                for(int j=max(0,i-32);j<=min(int(fits.size())-1,i+32);j++){
                    if(!fits[j].valid||frames[j].pass!=frames[i].pass)continue;
                    double w=1.-abs(i-j)/33.;
                    meanAngle+=fits[j].angle*w;meanShift+=fits[j].shift*w;sum+=w;
                }
                if(sum<5.)continue;
                V angle=f.angle-meanAngle*(.35/sum),shift=f.shift-meanShift*(.35/sum);
                double bound=length(shift)+radius*length(angle);
                if(!(bound>1.e-5&&bound<.55))continue;
                // A stereo correction and an optional surface correction
                // share a single budget for this view. Both rotations use
                // the same center and the bounding radius encloses the part.
                double used=0,rotation=0;
                if(cameras){
                    const Pose& first=(*cameras)[i];
                    rotation=acos(clamp(.5*(cv::trace(first.R)-1.),-1.,1.));
                    used=length(first(pivot)-pivot)+radius*rotation;
                }
                double scale=min({1.,(.20-used)/bound,(.003-rotation)/max(length(angle),1.e-8)});
                if(scale<=1.e-6)continue;
                extent=max(extent,used+bound*scale);
                candidate[i].R=passfit::rotation(angle*scale);
                candidate[i].t=pivot+shift*scale-candidate[i].R*pivot;
                moved++;
            }
            compare(candidate,joint?"joint":"surface",moved,extent);
        }
        if(winner.empty()){
            reason="No clear gain on reserved patches";return;
        }
        for(int i=0;i<int(fits.size());i++){
            auto& c=winner[i];
            Pose p;
            for(int j=0;j<3;j++){
                auto& h=poses[i*3+j];
                for(int k=0;k<3;k++)p.R(j,k)=h[k];
                p.t[j]=h[3];
            }
            M R=c.R*p.R;V t=c(p.t);
            for(int j=0;j<3;j++)
                poses[i*3+j]=cv::Vec4f(float(R(j,0)),float(R(j,1)),float(R(j,2)),float(t[j]));
        }
        reason="Lower residuals on reserved patches";applied=true;
    }
};
