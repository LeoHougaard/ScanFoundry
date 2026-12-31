// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "marker_bundle.hpp"
#include "laser_model.hpp"

namespace optical {
// Alternate camera and target updates in rectified image coordinates.
// A centimeter of parallax and a centimeter along the viewing direction
// have very different pixel costs. The measured coordinates and their
// correspondences stay fixed. There is no scale or intrinsic parameter.
struct Bundle : MarkerBundle {
    using Six=passfit::Vec6;
    using System=passfit::Mat6;
    struct Target {
        M H=M::zeros();
        V rhs{};
        int count=0;
    };
    struct Cost {
        vector<double> image,space;
        void append(const Cost& other){
            image.insert(image.end(),other.image.begin(),other.image.end());
            space.insert(space.end(),other.space.begin(),other.space.end());
        }
        void add(V pixels,V delta){
            image.push_back(length(pixels));
            space.push_back(length(delta));
        }
    };
    int checks=0,passes=0,anchored=0;
    double oldPx=0,newPx=0,oldMm=0,newMm=0;
    double tailPx=0,nextPx=0,tailMm=0,nextMm=0;
    void summarize(const Cost& before,const Cost& after){
        checks=int(before.image.size());
        if(!checks)return;
        oldPx=passfit::percentile(before.image,.5);newPx=passfit::percentile(after.image,.5);
        oldMm=passfit::percentile(before.space,.5);newMm=passfit::percentile(after.space,.5);
        tailPx=passfit::percentile(before.image,.9);nextPx=passfit::percentile(after.image,.9);
        tailMm=passfit::percentile(before.space,.9);nextMm=passfit::percentile(after.space,.9);
    }
    static V residual(const Model& model,V raw,V pred){
        double a=model.fx/raw[2],b=model.fx/pred[2];
        double u=pred[0]*b-raw[0]*a;
        return {u,u-model.baseline*(b-a),pred[1]*b-raw[1]*a};
    }
    static M information(const Model& model,V pred,V pixels,V delta,const M& camera,double scale){
        double k=model.fx/pred[2],iz=1./pred[2];
        M j=M(k,0,-k*pred[0]*iz,k,0,-k*(pred[0]-model.baseline)*iz,0,k,-k*pred[1]*iz)*camera;
        double p=.26*scale,d=.24*scale;
        double guard=1./(1.+delta.dot(delta)/(d*d));
        M H=M::zeros();double sum=0;
        for(int i=0;i<3;i++){
            double w=guard/(1.+pixels[i]*pixels[i]/(p*p));
            V v(j(i,0),j(i,1),j(i,2));
            H+=v*v.t()*w;sum+=w;
        }
        // Keep some metric information even for nearly parallel rays.
        return H+M::eye()*(4.*sum/3.);
    }
    static bool reserved(int i,int id,int fold){return (unsigned(i)+33u*unsigned(id))%5u==unsigned(fold);}
    static bool stable(const View& v){
        if(v.dots.size()<5)return false;
        V center{};M scatter=M::zeros();
        for(auto& d:v.dots)center+=d.from;
        center*=1./v.dots.size();
        for(auto& d:v.dots)scatter+=(d.from-center)*(d.from-center).t();
        V values;
        return cv::eigen(scatter,values)&&values[1]>40.*v.dots.size();
    }
    static Points solve(const Model& model,const Capture& scan,vector<View>& views,bool image){
        constexpr double arm=50.;
        Points targets=scan.world;
        V pivot=meanPt(targets);
        Matches gauge;
        for(int j=0;j<int(targets.size());j++)gauge.emplace_back(j,j);
        for(auto& v:views)if(!stable(v))v.dots.clear();
        for(int it=0;it<9;it++){
            vector<Target> sums(targets.size());
            double scale=it==0?2.8:it==1?1.54:1.;
            for(int i=0;i<int(views.size());i++){
                auto& view=views[i];if(view.dots.empty())continue;
                const auto& pose=scan.frames[i].pose;
                auto& move=view.update;
                System H=System::eye()*(image?.12:.03);
                Six rhs{};
                M camera=pose.R.t()*move.R.t();
                array<M,64> info;
                int k=0;
                for(auto& d:view.dots){
                    V q=move(d.from),r=targets[d.id]-q,a=(q-pivot)*(1./arm);
                    V raw=pose.R.t()*(d.from-pose.t),pred=raw+camera*r;
                    if(!(raw[2]>100&&pred[2]>100)){k=-1;break;}
                    auto &W=info[k++];
                    if(image)W=information(model,pred,residual(model,raw,pred),r,camera,scale);
                    else W=M::eye()*(1./(1.+r.dot(r)/(.16*.16*scale*scale)));
                    cv::Matx<double,3,6> J{1,0,0,0,a[2],-a[1],0,1,0,-a[2],0,a[0],0,0,1,a[1],-a[0],0};
                    auto A=J.t()*W;H+=A*J;rhs+=A*r;
                }
                Six delta;
                if(k<0||!cv::solve(H,rhs,delta,cv::DECOMP_CHOLESKY)||!(delta.dot(delta)<.9*.9)){
                    view.dots.clear();view.update={};continue;
                }
                M R=passfit::rotation(V(delta[3],delta[4],delta[5])*(1./arm));
                move.R=R*move.R;
                move.t=R*(move.t-pivot)+pivot+V(delta[0],delta[1],delta[2]);
                k=0;
                for(auto& d:view.dots){
                    auto& s=sums[d.id];auto& W=info[k++];
                    s.H+=W;s.rhs+=W*(move(d.from)-targets[d.id]);s.count++;
                }
            }
            for(int j=0;j<int(sums.size());j++){
                auto& s=sums[j];V delta;
                if(s.count>=6&&cv::solve(s.H+M::eye()*.02,s.rhs,delta,cv::DECOMP_CHOLESKY))
                    targets[j]+=delta;
            }
            // Fix the 6 free rigid degrees of freedom without changing
            // any distance, including when the target pattern is planar.
            auto anchor=rigid(targets,scan.world,gauge);
            if(!(length(anchor(pivot)-pivot)<1.))return {};
            for(auto& p:targets)p=anchor(p);
            for(auto& v:views)if(!v.dots.empty()){
                v.update.R=anchor.R*v.update.R;v.update.t=anchor(v.update.t);
            }
        }
        return targets;
    }
    // A partial arc can constrain the relative motion very well, yet
    // leave a common tilt of all views poorly determined. A rigid change
    // of the bundle's reference frame costs zero reprojection error.
    // In this case keep the robust average pose near the original plate
    // frame. No part samples, normals or assumed dimensions enter here.
    static bool anchorPartial(const Model& model,const Capture& scan,vector<View>& views){
        V center=meanPt(scan.world),shift{},angle{};
        M bearings=M::zeros();
        int count=0;
        double sum=0;
        for(int i=0;i<int(views.size());i++){
            auto& view=views[i];
            if(view.dots.empty())continue;
            V ray=cv::normalize(scan.frames[i].pose(V(.5*model.baseline,0,0))-center);
            bearings+=ray*ray.t();count++;
            auto& q=view.update;auto& R=q.R;
            V omega=.5*V(R(2,1)-R(1,2),R(0,2)-R(2,0),R(1,0)-R(0,1));
            V move=q(center)-center;
            double w=1./(1.+move.dot(move)/.01+omega.dot(omega)/.000016);
            shift+=move*w;angle+=omega*w;sum+=w;
        }
        V values;
        if(!count||sum<1||!cv::eigen(bearings,values))return false;
        // The smallest eigenvalue is the mean squared bearing along
        // the least sampled direction. Taper the change for wider sweeps.
        double amount=clamp((.10-values[2]/count)/.06,0.,1.)/sum;
        if(amount<=0)return false;
        M orientation=passfit::rotation(-amount*angle);
        for(auto& view:views)if(!view.dots.empty()){
            auto& q=view.update;
            q.R=orientation*q.R;
            q.t=center+orientation*(q.t-center-amount*shift);
        }
        return true;
    }
    bool propose(const Model& model,const Capture& scan,const M& grid,V origin,V pivot,double radius,
                 Cost* first=nullptr,Cost* last=nullptr){
        vector<View> views;
        if(!associate(scan,views))return false;
        // Hold exactly the same correspondences out of both solutions.
        // The original tracked poses used those targets, so comparing the
        // trial directly with their training error would bias the decision.
        // Each measured correspondence gets one chance to test the
        // solution without participating in that fit. This reduces the
        // dependence of the upper tail on which markers were held out.
        array<Cost,5> initial,proposedCost;
        array<bool,5> valid{};
        cv::parallel_for_(cv::Range(0,5),[&](cv::Range span){
            for(int fold=span.start;fold<span.end;fold++){
                vector<View> base=views;
                for(int i=0;i<int(base.size());i++){
                    auto& dots=base[i].dots;
                    dots.erase(remove_if(dots.begin(),dots.end(),[&](auto& d){return reserved(i,d.id,fold);}),dots.end());
                }
                auto trial=base;
                auto reference=solve(model,scan,base,false);
                auto proposed=solve(model,scan,trial,true);
                if(reference.empty()||proposed.empty())continue;
                for(int i=0;i<int(views.size());i++){
                    if(base[i].dots.empty()||trial[i].dots.empty())continue;
                    const auto& pose=scan.frames[i].pose;
                    for(auto& d:views[i].dots)if(reserved(i,d.id,fold)){
                        auto score=[&](Cost& cost,const Pose& m,V target){
                            V raw=pose.R.t()*(d.from-pose.t);
                            V delta=pose.R.t()*(m.R.t()*(target-m(d.from)));
                            cost.add(residual(model,raw,raw+delta),delta);
                        };
                        score(initial[fold],base[i].update,reference[d.id]);
                        score(proposedCost[fold],trial[i].update,proposed[d.id]);
                    }
                }
                valid[fold]=true;
            }
        });
        Cost before,after;
        for(int fold=0;fold<5;fold++){
            if(!valid[fold])return false;
            before.append(initial[fold]);after.append(proposedCost[fold]);
        }
        summarize(before,after);
        if(checks<60||!(newPx<.93*oldPx&&newMm<=oldMm+.007&&
                       nextPx<=tailPx+.01&&nextMm<=tailMm+.015))return false;
        if(solve(model,scan,views,true).empty())return false;
        bool partial=anchorPartial(model,scan,views);
        if(!exportPoses(views,grid,origin,pivot,radius))return false;
        passes=1;anchored=partial?1:0;
        if(first&&last){first->append(before);last->append(after);}
        return true;
    }
    // Fit marker journals independently, including after a rigid change of
    // coordinates. Frame times in a second take can restart at zero. Never
    // associate that take's observations with markers from the base take.
    bool proposePasses(const Model& model,const Capture& scan,const M& grid,V origin,V pivot,double radius){
        if(scan.frames.back().pass==0)return propose(model,scan,grid,origin,pivot,radius);
        corrections.resize(scan.frames.size());
        Cost first,last;
        for(size_t start=0,end;start<scan.frames.size();start=end){
            int id=scan.frames[start].pass;
            end=start+1;
            while(end<scan.frames.size()&&scan.frames[end].pass==id)end++;
            if(id<0||id>int(scan.passJournals.size())||id>int(scan.passTargets.size()))continue;
            if(id==0&&(scan.table||scan.markerModel!=1))continue;
            const auto& dots=id?scan.passJournals[id-1]:scan.observations;
            if(dots.empty())continue;
            Capture part;part.markerModel=1;
            part.world=id?scan.passTargets[id-1]:scan.world;
            part.observations=dots;
            part.frames.reserve(end-start);
            for(size_t i=start;i<end;i++){
                const auto& src=scan.frames[i];
                Frame f{src.pose,{},src.error,src.flipped};
                f.hasFit=src.hasFit;f.seconds=src.seconds;
                part.frames.push_back(move(f));
            }
            Bundle trial;
            if(!trial.propose(model,part,grid,origin,pivot,radius,&first,&last))continue;
            copy(trial.corrections.begin(),trial.corrections.end(),corrections.begin()+start);
            moved+=trial.moved;bound=max(bound,trial.bound);
            passes++;anchored+=trial.anchored;
        }
        summarize(first,last);
        return passes>0;
    }
};
}
