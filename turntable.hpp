// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "store.hpp"

// Offline fixed-camera refinement. Every retained pose is measured against
// markers. Constant-speed extrapolation only seeds the next search.
struct Observation {double time; Points dots; Cloud points;};
inline double median(vector<double> x){
    auto m=x.begin()+x.size()/2;
    nth_element(x.begin(),m,x.end());return *m;
}
inline M rotation(V n,double a){
    M K(0,-n[2],n[1],n[2],0,-n[0],-n[1],n[0],0);
    return M::eye()+K*sin(a)+(K*K)*(1-cos(a));
}
struct TableFit{
    V n,center;
    double speed=0,spread=0;
    Pose at(double angle)const{
        M R=rotation(n,angle);
        return {R,center-R*center};
    }
    bool estimate(const vector<Observation>& observations){
        if(observations.size()<60)return false;
        Points marks;
        for(size_t i=0;i<observations.size();i+=5)
            for(auto p:observations[i].dots)marks.push_back(p);
        if(marks.size()<80)return false;
        // Robustly estimate the marker plane.
        center=meanPt(marks);
        mt19937 rng(19);
        size_t best=0;
        for(int sample=0;sample<80;sample++){
            V p=marks[rng()%marks.size()],a=marks[rng()%marks.size()],b=marks[rng()%marks.size()];
            V normal=(a-p).cross(b-p);
            if(length(normal)<200)continue;
            normal*=1./length(normal);
            size_t votes=0;
            for(auto m:marks)votes+=abs(normal.dot(m-p))<1.25;
            if(votes>best){best=votes;n=normal;center=p;}
        }
        if(best<marks.size()/2)return false;
        for(int pass=1;pass<4;pass++){
            Points inliers;
            for(V p:marks)if(abs(n.dot(p-center))<1.5)inliers.push_back(p);
            if(inliers.size()<marks.size()*.55)return false;
            center=meanPt(inliers);
            M cov=M::zeros();
            for(V p:inliers)cov+=(p-center)*(p-center).t();
            M u,vt;V sv;
            cv::SVD::compute(cov,sv,u,vt);
            n=V(vt(2,0),vt(2,1),vt(2,2));if(n[2]>0)n=-n;
            spread=sqrt(sv[2]/inliers.size());
        }
        if(spread>1.0)return false;
        // Linear velocity field from two-way nearest marker observations.
        V ex=n.cross(V(0,1,0));ex*=1./length(ex);
        V ey=n.cross(ex);
        struct Row{V a;double b;};
        vector<Row> rows;
        size_t j=0;
        for(size_t i=0;i<observations.size();i+=3){
            auto& a=observations[i];
            while(j<observations.size() && observations[j].time-a.time<.42)j++;
            if(j>=observations.size())break;
            auto& b=observations[j];double dt=b.time-a.time;
            if(dt>.7)continue;
            for(auto [u,v]:nearest(a.dots,b.dots,Pose{},5)){
                V mid=(a.dots[u]+b.dots[v])*.5-center;
                V vel=(b.dots[v]-a.dots[u])/dt;
                rows.push_back({{1,0,-mid.dot(ey)},vel.dot(ex)});
                rows.push_back({{0,1,mid.dot(ex)},vel.dot(ey)});
            }
        }
        if(rows.size()<100)return false;
        V fit{};
        for(int pass=0;pass<5;pass++){
            M A=M::zeros();V B{};
            for(auto r:rows){
                double e=abs(r.b-fit.dot(r.a));
                double w=pass==0 ? 1 : 1./(1.+4*e*e);
                A+=w*(r.a*r.a.t());B+=r.a*(r.b*w);
            }
            fit=A.inv(cv::DECOMP_SVD)*B;
        }
        speed=fit[2];
        if(abs(speed)<.009 || abs(speed)>.23)return false;
        V off=(-fit[1]*ex+fit[0]*ey)*(1./speed);
        if(length(off)>80)return false;
        center+=off;
        // Short tracks give a noisy pivot. Refine it against long chords,
        // fitting the angular speed jointly so a speed error cannot bias it.
        for(double lag:{2.,5.,10.,15.,20.}){
            for(int iter=0;iter<3;iter++){
                M A=M::zeros(); V B{}; int votes=0;
                size_t k=0;
                for(size_t i=0;i<observations.size();i+=7){
                    const auto &a=observations[i];
                    while(k<observations.size() && observations[k].time-a.time<lag)k++;
                    if(k==observations.size())break;
                    const auto &b=observations[k];
                    double dt=b.time-a.time;
                    if(dt>lag+.2)continue;
                    Pose T=at(speed*dt);
                    V u=ex-T.R*ex,v=ey-T.R*ey;
                    for(auto [l,r]:nearest(a.dots,b.dots,T,2.5)){
                        V p=T(a.dots[l]),diff=b.dots[r]-p;
                        if(abs(n.dot(p-center))>1.3)continue;
                        V g=n.cross(p-center)*dt;
                        double weight=1./(1+diff.dot(diff)*4);
                        for(auto e:{ex,ey}){
                            V jac(u.dot(e),v.dot(e),g.dot(e));
                            A+=weight*(jac*jac.t());B+=jac*(weight*diff.dot(e));
                        }
                        votes++;
                    }
                }
                if(votes<60)break;
                V d=A.inv(cv::DECOMP_SVD)*B;
                if(length(V(d[0],d[1],0))>5 || abs(d[2])>abs(speed)*.04)break;
                center+=ex*d[0]+ey*d[1];speed+=d[2];
            }
        }
        return true;
    }
    bool refine(vector<Observation>& all,Capture& scan){
        if(!estimate(all))return false;
        vector<Frame> out;
        Points map,pending;
        vector<int> counts;
        // Bootstrap against the entire revolution. A marker must recur in
        // different frames. This also lets tracking restart after occlusion.
        for(size_t k=0;k<all.size();k+=4){
            auto &o=all[k];auto T=at(-speed*o.time);
            for(auto p:o.dots){
                V m=T(p);
                if(abs(n.dot(m-center))>1.3)continue;
                int idx=-1;double best=2.5;
                for(int i=0;i<int(map.size());i++){
                    double e=length(map[i]-m);
                    if(e<best){idx=i;best=e;}
                }
                if(idx>=0){map[idx]+=(m-map[idx])*(1./++counts[idx]);}
                else if(map.size()<160){map.push_back(m);counts.push_back(1);}
            }
        }
        for(int i=int(map.size())-1;i>=0;i--)if(counts[i]<6){
            map.erase(map.begin()+i);counts.erase(counts.begin()+i);
        }
        if(map.size()<5)return false;
        double previous=0,prevAngle=0;
        int total=0;
        for(auto &o:all){
            o.dots.erase(remove_if(o.dots.begin(),o.dots.end(),[&](V v){return abs(n.dot(v-center))>1.5;}),o.dots.end());
            if(o.dots.size()<3)continue;
            double angle=prevAngle-(o.time-previous)*speed;
            double prediction=angle;
            Matches pairs;
            for(double range:{3.5,1.6,1.0}){
                auto pose=at(angle);
                pairs=nearest(o.dots,map,pose,range);
                if(pairs.size()<3)break;
                vector<double> corrections;
                for(auto [i,j]:pairs){
                    V a=pose(o.dots[i])-center,b=map[j]-center;
                    if(length(a)>12)corrections.push_back(atan2(n.dot(a.cross(b)),a.dot(b)-n.dot(a)*n.dot(b)));
                }
                if(!corrections.empty())angle+=median(corrections);
            }
            if(pairs.size()<3)continue;
            auto pose=at(angle);
            double ss=0;
            for(auto [i,j]:pairs){auto e=pose(o.dots[i])-map[j];ss+=e.dot(e);}
            double rms=sqrt(ss/pairs.size());
            if(rms>.68 || (pairs.size()==3 && (rms>.40 || abs(angle-prediction)>.012)))continue;
            previous=o.time;prevAngle=angle;
            Points fresh;
            for(auto a:o.dots){
                V p=pose(a);
                if(abs(n.dot(p-center))<1.8 && none_of(map.begin(),map.end(),[&](V m){return length(m-p)<7;}))fresh.push_back(p);
            }
            for(auto [i,j]:nearest(fresh,pending,Pose{},.65)){
                if(map.size()>=80)break;
                map.push_back((fresh[i]+pending[j])*.5);counts.push_back(2);
            }
            pending=move(fresh);
            if(o.points.size()<40)continue;
            for(auto [i,j]:pairs)if(counts[j]<40){counts[j]++;map[j]+=(pose(o.dots[i])-map[j])*(1./counts[j]);}
            total+=int(o.points.size());
            out.push_back({pose,move(o.points),rms});
        }
        if(out.size()<all.size()*.40 || out.size()<scan.frames.size()*.8)return false;
        scan.samples=total;scan.frames=move(out);scan.world=move(map);
        scan.rejected=int(all.size()-scan.frames.size());
        scan.table=true;scan.radiansPerSec=speed;
        vector<double> angles;
        V x=cv::normalize(n.cross(V(0,1,0)));
        for(auto &f:scan.frames){
            V y=f.pose.R*x;
            angles.push_back(atan2(n.dot(x.cross(y)),x.dot(y)));
        }
        sort(angles.begin(),angles.end());angles.push_back(angles.front()+2*CV_PI);
        for(size_t i=1;i<angles.size();i++)scan.gap=max(scan.gap,(angles[i]-angles[i-1])*180/CV_PI);
        return true;
    }
};
