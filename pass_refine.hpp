// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "store.hpp"

// Optional, bounded point-to-plane ICP for two passes with an existing
// marker or landmark alignment. Rigid only. No adjustment of part scale.
// Keep the first pass as the fixed reference even after multiple additions.
namespace passfit {
struct Patch {
    P p{},normal{},eye{};
    int hits=0;
    float confidence=0;
};
struct Fragment {
    // Bounded by the same part cylinder used for the overlap check.
    static constexpr int width=268,depth=204;
    static constexpr float cell=.5f;
    vector<int> bins;
    vector<Patch> points;
    static int index(P p){
        return int(p[0]/cell+134)+width*(int(p[1]/cell+134)+width*int(p[2]/cell+5));
    }
    bool build(const Capture& data,const Pose& local){
        bins.assign(width*width*depth,-1);
        for(auto& f:data.frames){
            if(f.pass)continue;
            Pose T{local.R*f.pose.R,local(f.pose.t)};
            for(P a:f.xyz){
                P p(T(V(a)));
                if(p[2]<2||p[2]>96||p[0]*p[0]+p[1]*p[1]>64*64)continue;
                int &id=bins[index(p)];
                if(id<0){
                    if(points.size()>=450000)return false;
                    id=int(points.size());points.emplace_back();
                }
                auto& q=points[id];q.p+=p;q.hits++;
                q.eye+=P(T.t)-p;
            }
        }
        if(points.size()<1000)return false;
        for(auto& a:points)a.p*=1.f/a.hits;
        // Calculate normals from neighbouring centroids, at most one vote
        // per voxel. Positions stay fixed until all planes are estimated.
        vector<P> smoothed(points.size());
        cv::parallel_for_(cv::Range(0,int(points.size())),[&](cv::Range range){
            for(int j=range.start;j<range.end;j++){
                auto& a=points[j];
                int idx=index(a.p);
                double weight=0;V mean{};M cov=M::zeros();int neighbours=0;
                for(int z=-3;z<=3;z++)for(int y=-3;y<=3;y++)for(int x=-3;x<=3;x++){
                    int id=bins[idx+x+width*(y+width*z)];
                    if(id<0)continue;
                    const auto& b=points[id];
                    V d=V(b.p-a.p);
                    double w=1.-d.dot(d)/(1.25*1.25);
                    if(w<=0)continue;
                    w*=min(1.,.3*b.hits);
                    weight+=w;mean+=d*w;cov+=(d*d.t())*w;neighbours++;
                }
                if(neighbours<7||weight<2.5)continue;
                mean*=1./weight;cov=cov*(1./weight)-mean*mean.t();
                V values;M axes;
                if(!cv::eigen(cov,values,axes)||values[1]<.034||values[2]>.4*values[1])continue;
                V n(axes(2,0),axes(2,1),axes(2,2));
                if(n.dot(V(a.eye))<0)n=-n;
                if(n.dot(cv::normalize(V(a.eye)))<.10)continue;
                a.normal=P(n);
                a.confidence=float(min(1.,.25*a.hits)*(1.-values[2]/values[1]));
                smoothed[j]=a.p+P(n*clamp(n.dot(mean),-.3,.3));
            }
        });
        for(size_t i=0;i<points.size();i++)if(points[i].confidence)points[i].p=smoothed[i];
        return true;
    }
    const Patch* closest(P p,P direction,float radius=.85f) const{
        if(abs(p[0])>65||abs(p[1])>65||p[2]<0||p[2]>97)return nullptr;
        int idx=index(p);
        float best=radius*radius;
        int limit=radius<=1.f?2:3; // bounded by the guard band in index()
        const Patch* found=nullptr;
        for(int z=-limit;z<=limit;z++)for(int y=-limit;y<=limit;y++)for(int x=-limit;x<=limit;x++){
            int i=bins[idx+x+width*(y+width*z)];
            if(i<0)continue;
            auto& a=points[i];P d=a.p-p;
            float dd=d.dot(d);
            if(dd<best && a.normal.dot(direction)>.80f){best=dd;found=&a;}
        }
        return found;
    }
};
using Vec6=cv::Vec<double,6>;
using Mat6=cv::Matx<double,6,6>;
inline M rotation(V v){
    double theta=length(v);
    if(theta<1.e-12)return M::eye();
    V t=v*(1./theta);
    M w(0,-t[2],t[1],t[2],0,-t[0],-t[1],t[0],0);
    return M::eye()+w*sin(theta)+w*w*(1.-cos(theta));
}
inline double percentile(vector<double> v,double p){
    auto k=v.begin()+size_t((v.size()-1)*p);
    nth_element(v.begin(),k,v.end());return *k;
}
// Large, explicitly requested changes of pose on a flat marker plate.
// Correlate the XY density of occupied 3D cells at several rotations. These
// images supply initial guesses only. Rank each refined pose on the 3D
// training data, then challenge the winner on separate source patches.
struct Upright {
    struct Proposal {Pose move;double yaw=0,score=0;};
    struct Candidate {Pose move;double score=0;int pairs=0;};
    vector<Candidate> candidates;
    static bool similar(const Pose& a,const Pose& b,V pivot){
        return length(a(pivot)-b(pivot))<2.5 && cv::trace(a.R*b.R.t())>2.96;
    }
    static cv::Mat raster(const Fragment& f,const vector<int>* selected=nullptr){
        cv::Mat grid=cv::Mat::zeros(133,133,CV_32F);
        auto record=[&](const Patch& a){
            if(!a.confidence)return;
            grid.at<float>(cvRound(a.p[1])+66,cvRound(a.p[0])+66)++;
        };
        if(selected)for(int i:*selected)record(f.points[i]);
        else for(auto& p:f.points)record(p);
        // Saturation stops a single densely sampled wall from dominating.
        cv::min(grid,12.,grid);cv::sqrt(grid,grid);
        cv::GaussianBlur(grid,grid,{7,7},1.1);
        return grid;
    }
    static vector<Proposal> guesses(const Fragment& target,const Fragment& source,const vector<int>& fit){
        cv::Mat fixed=raster(target),moving=raster(source,&fit),pad,rotated,cc;
        const int reach=72;
        cv::copyMakeBorder(fixed,pad,reach,reach,reach,reach,cv::BORDER_CONSTANT);
        double norm=cv::norm(fixed);
        auto test=[&](double yaw){
            auto matrix=cv::getRotationMatrix2D({66,66},-yaw,1.);
            cv::warpAffine(moving,rotated,matrix,moving.size());
            cv::matchTemplate(pad,rotated,cc,cv::TM_CCORR);
            cv::Point pos;double val=0;
            cv::minMaxLoc(cc,nullptr,&val,nullptr,&pos);
            M R=rotation(V(0,0,yaw*CV_PI/180.));
            return Proposal{{R,V(pos.x-reach,pos.y-reach,0)},yaw,val/max(1.,norm*cv::norm(rotated))};
        };
        vector<Proposal> trial,out;
        for(int angle=-180;angle<180;angle+=4)trial.push_back(test(angle));
        sort(trial.begin(),trial.end(),[](auto& a,auto& b){return a.score>b.score;});
        for(auto& x:trial){
            if(x.score<max(.36,trial.front().score*.72)||out.size()>=8)break;
            bool duplicate=false;
            for(auto& y:out)if(abs(remainder(x.yaw-y.yaw,360.))<15.)duplicate=true;
            if(duplicate)continue;
            auto best=x;
            for(int d:{-2,-1,1,2}){
                auto next=test(x.yaw+d);
                if(next.score>best.score)best=next;
            }
            out.push_back(best);
        }
        return out;
    }
    template<class Fit>void search(const Fragment& target,const Fragment& source,
                                   const vector<int>& fit,V pivot,Fit solve){
        auto trials=guesses(target,source,fit);
        for(auto& trial:trials){
            Pose T=trial.move;
            int pairs=0;
            if(!solve(T,pairs))continue;
            double score=0;int n=0;
            for(size_t i=0;i<fit.size();i+=max(size_t(1),fit.size()/12000)){
                auto& a=source.points[fit[i]];
                V p=T(V(a.p));
                auto b=target.closest(P(p),P(T.R*V(a.normal)));n++;
                if(!b)continue;
                double r=V(b->normal).dot(p-V(b->p))/.16;
                score+=1./(1.+r*r);
            }
            Candidate item{T,score/max(1,n),pairs};
            bool duplicate=false;
            for(auto& other:candidates)if(similar(other.move,item.move,pivot)){
                if(item.score>other.score)other=item;
                duplicate=true;break;
            }
            if(!duplicate)candidates.push_back(item);
        }
        sort(candidates.begin(),candidates.end(),[](auto& a,auto& b){return a.score>b.score;});
    }
};

struct Check {
    int training=0,checking=0,regions=0;
    bool applied=false;
    string reason="Insufficient overlapping detail.";
    double shift=0,angle=0,old50=0,new50=0,old90=0,new90=0;
    bool scored=false;
    bool part=false,accepted=false,upright=false;
    int tried=0,shared=0;
    double alternative=0,common50=0,other50=0;
    double covered0=0,covered1=0,tilt=0;
    Pose change;
    string json()const{
        ostringstream s;
        s<<"{\"applied\":"<<(applied?"true":"false")<<",\"reason\":"<<quoted(reason)
         <<",\"fit_sites\":"<<training<<",\"check_sites\":"<<checking<<",\"check_regions\":"<<regions;
        if(scored)s<<",\"shift_mm\":"<<shift<<",\"angle_deg\":"<<angle
                  <<",\"median_mm\":["<<old50<<","<<new50<<"],\"p90_mm\":["<<old90<<","<<new90<<"]";
        if(upright){
            s<<",\"candidates\":"<<tried;
            if(tried>1)s<<",\"alternative_fraction\":"<<alternative<<",\"shared_sites\":"<<shared
                        <<",\"shared_median_mm\":["<<common50<<","<<other50<<"]";
        }
        if(part)s<<",\"mode\":"<<quoted(upright?"upright":"part")<<",\"tilt_deg\":"<<tilt
                 <<",\"supported_fraction\":["<<covered0<<","<<covered1<<"]";
        s<<"}";return s.str();
    }
    void solve(const Capture& base,const Capture& extra,V center,V normal,bool alignPart=false,bool repositioned=false){
        *this=Check{};part=alignPart||repositioned;upright=repositioned;
        V u=cv::normalize(V(0,1,0).cross(normal));
        if(length(u)<.99)u=cv::normalize(V(1,0,0).cross(normal));
        V v=normal.cross(u);
        M axes(u[0],u[1],u[2],v[0],v[1],v[2],normal[0],normal[1],normal[2]);
        Pose local{axes,-(axes*center)};
        Fragment target,source;
        if(!target.build(base,local)||!source.build(extra,local))return;
        vector<int>().swap(source.bins);
        struct TestPair {P p,q,n;int tile;P direction;};
        vector<TestPair> test;
        vector<int> fit;
        // Reserve roughly one in four 10 mm regions before fitting. Use
        // only their interiors for the final check, reducing edge overlap.
        V pivot{};
        for(int i=0;i<int(source.points.size());i++){
            auto& a=source.points[i];
            if(!a.confidence)continue;
            int id=0;bool interior=true;
            for(float x:a.p.val){
                double p=x+145;int k=int(floor(p/10.));
                double r=p-k*10;
                if(r<1.45||r>8.55)interior=false;
                id=64*id+k;
            }
            unsigned code=unsigned(id)*2654435761U;
            if((code>>30)==0){
                if(interior){
                    auto b=target.closest(a.p,a.normal);
                    if(b)test.push_back({a.p,b->p,b->normal,id,a.normal});
                    else if(part)test.push_back({a.p,{},{},id,a.normal});
                }
            }else {fit.push_back(i);pivot+=V(a.p);}
        }
        checking=int(test.size());
        set<int> tiles;for(auto a:test)tiles.insert(a.tile);
        regions=int(tiles.size());
        if(fit.size()<600||checking<160||regions<5)return;
        pivot*=1./double(fit.size());
        Pose R;
        auto iterate=[&](Pose& R,int& pairs){
            int stride=max(1,int(fit.size()/(upright?5200:part?9000:24000)));
            for(int iter=0;iter<(upright?25:part?36:12);iter++){
                Mat6 A=Mat6::zeros();Vec6 B{};
                int count=0;
                double width=part?max(.155,.75*pow(.91,iter)):max(.16,.38*pow(.8,iter));
                float radius=part?float(max(.78,1.50*pow(.94,iter))):.85f;
                for(size_t k=0;k<fit.size();k+=stride){
                    auto& a=source.points[fit[k]];
                    V p=R(V(a.p));
                    auto b=target.closest(P(p),P(R.R*V(a.normal)),radius);
                    if(!b)continue;
                    V n=b->normal;
                    double e=n.dot(V(b->p)-p);
                    double s=1+pow(e/width,2);
                    double weight=sqrt(a.confidence*b->confidence)/(part?s*sqrt(s):s*s);
                    V g=(p-pivot).cross(n)*(1./25);
                    Vec6 row(g[0],g[1],g[2],n[0],n[1],n[2]);
                    A+=(row*row.t())*weight;B+=row*(weight*e);count++;
                }
                pairs=count;
                if(count<500||size_t(count*stride)*3<fit.size())return false;
                Vec6 ev,delta;
                if(!cv::eigen(A,ev)||ev[5]<.002*ev[0]||!cv::solve(A,B,delta,cv::DECOMP_CHOLESKY)){
                    reason="Weak constraint on rotation or translation.";return false;
                }
                M rot=rotation(V(delta[0],delta[1],delta[2])*(1./25));
                R.t=pivot+rot*(R.t-pivot)+V(delta[3],delta[4],delta[5]);
                R.R=rot*R.R;
                shift=length(R(pivot)-pivot);
                angle=acos(clamp((cv::trace(R.R)-1.)*.5,-1.,1.))*180/CV_PI;
                if(!(upright?(shift<75.&&length(R.t)<100.):part?(angle<8. && shift<8. && length(R.t)<9.):(angle<.45 && shift<.35 && length(R.t)<.4))){
                    reason="Correction exceeds the rigid alignment limit.";return false;
                }
                if(iter>=4&&delta.dot(delta)<1.e-9)break;
            }
            return true;
        };
        Upright search;
        if(upright){
            search.search(target,source,fit,pivot,iterate);
            tried=int(search.candidates.size());
            if(!tried){reason="No stable upright fit. Use landmarks.";return;}
            auto& best=search.candidates.front();
            R=best.move;training=best.pairs;
            shift=length(R(pivot)-pivot);
            angle=acos(clamp((cv::trace(R.R)-1.)*.5,-1.,1.))*180/CV_PI;
        }else if(!iterate(R,training))return;
        vector<double> before,after;
        if(part){
            // The plate provides a strong prior on up and height. A part
            // turned over or stood on another side needs landmark alignment.
            tilt=acos(clamp(R.R(2,2),-1.,1.))*180/CV_PI;
            if(tilt>.9||abs(R.t[2])>.45){
                reason="Part height or tilt changed. Use landmarks.";return;
            }
            // Use the identical reserved source sites for both estimates.
            // Missing target matches incur the full search radius. A move
            // that simply loses difficult regions cannot improve the score.
            auto residual=[](V point,const Patch* b){
                return b?abs(V(b->normal).dot(point-V(b->p))):.85;
            };
            int matchedBefore=0,matchedAfter=0;
            set<int> supported;
            for(auto& t:test){
                V p=R(V(t.p));
                auto b=target.closest(P(p),P(R.R*V(t.direction)));
                double e0=t.n.dot(t.n)>.5?abs(V(t.n).dot(V(t.p-t.q))):.85;
                double e1=residual(p,b);
                before.push_back(e0);after.push_back(e1);
                if(e0<.20)matchedBefore++;
                if(e1<.20){matchedAfter++;supported.insert(t.tile);}
            }
            old50=percentile(before,.5);new50=percentile(after,.5);
            old90=percentile(before,.9);new90=percentile(after,.9);scored=true;
            covered0=double(matchedBefore)/checking;
            covered1=double(matchedAfter)/checking;
            regions=int(supported.size());
            if(regions<6||matchedAfter<150||covered1<.50||new50>.18){
                reason="Insufficient matching detail on reserved areas. Use landmarks.";return;
            }
            for(int candidate=1;candidate<tried;candidate++){
                // Check consistency where BOTH solutions have observable
                // surface. An alternative with fewer visible faces must
                // not lose simply because of where the camera was held.
                const auto& other=search.candidates[candidate].move;
                vector<double> bestErrors,otherErrors;
                int ok=0,better=0,alternativeBetter=0;
                for(size_t i=0;i<test.size();i++){
                    auto& t=test[i];V p=other(V(t.p));
                    auto b=target.closest(P(p),P(other.R*V(t.direction)));
                    double e=residual(p,b);
                    if(e<.20)ok++;
                    if(!b||after[i]>=.85)continue;
                    bestErrors.push_back(after[i]);otherErrors.push_back(e);
                    better+=after[i]+.05<e;alternativeBetter+=e+.05<after[i];
                }
                int matchedBoth=int(bestErrors.size());
                double fraction=double(ok)/checking;
                double a=matchedBoth?percentile(bestErrors,.50):0.;
                double b=matchedBoth?percentile(otherErrors,.50):0.;
                // Report the strongest competing overlap, even when there
                // are several candidate rotations on a repeating part.
                if(candidate==1||fraction>alternative){
                    alternative=fraction;shared=matchedBoth;common50=a;other50=b;
                }
                if(covered1<fraction+.035||matchedBoth<100||a+.009>b||
                   better-alternativeBetter<.04*matchedBoth){
                    reason="Multiple orientations fit. Choose common landmarks.";return;
                }
            }
            if(new50+.004<old50*.94&&covered1>=covered0-.01&&new90<=old90+.012){
                accepted=applied=true;
                reason="Part fit verified on reserved areas.";
                change.R=axes.t()*R.R*axes;
                change.t=center+axes.t()*R.t-change.R*center;
            }else if(covered0>.58&&old50<.13&&shift<.12&&angle<.18){
                accepted=true;reason="Marker fit already matches the part.";
            }else reason="Part fit inconclusive. Use landmarks.";
            return;
        }
        int lost=0;
        for(auto &t:test){
            V a=t.p,b=t.q,n=t.n;
            before.push_back(abs(n.dot(a-b)));
            after.push_back(abs(n.dot(R(a)-b)));
            lost+=length(R(a)-b)>.9;
        }
        old50=percentile(before,.5);new50=percentile(after,.5);
        old90=percentile(before,.9);new90=percentile(after,.9);scored=true;
        if(lost>checking*.03||new50+.002>=.98*old50||new90>old90+.003){
            reason="No clear gain in reserved areas.";return;
        }
        applied=true;
        reason="Smaller residuals in reserved areas.";
        change.R=axes.t()*R.R*axes;
        change.t=center+axes.t()*R.t-change.R*center;
    }
};
} // namespace passfit
