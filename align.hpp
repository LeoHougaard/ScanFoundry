// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "reader.hpp"
#include "pass_refine.hpp"
#include <unordered_set>

// Align multiple elevations using rigid, uniquely matched marker triangles.
// Surface overlap is checked independently because a part can slip on its plate.
struct Alignment {
    bool byPart=false;
    bool tryRefine=false,alignPart=false,upright=false;
    vector<passfit::Check> checks;
    vector<Pose> registrations;
    string checksJson()const{
        ostringstream s;
        s<<",\"surface_alignment\":[";
        for(size_t i=0;i<checks.size();i++)s<<(i?",":"")<<checks[i].json();
        // Base-frame coordinates in mm, in --add order. Include the
        // optional surface refinement only if it was actually applied.
        s<<"],\"pass_to_base\":["<<setprecision(14);
        for(size_t i=0;i<registrations.size();i++){
            auto& p=registrations[i];s<<(i?",":"")<<"[";
            for(int j=0;j<3;j++)
                s<<(j?",":"")<<"["<<p.R(j,0)<<","<<p.R(j,1)<<","<<p.R(j,2)<<","<<p.t[j]<<"]";
            s<<"]";
        }
        s<<"]";return s.str();
    }
    static Points readPicks(fs::path path){
        ifstream in(path);string line;Points points;
        while(getline(in,line)){
            istringstream row(line);V p;string trailing;
            if(!(row>>p[0]>>p[1]>>p[2]) || row>>trailing || !(p.dot(p)<1e7) || points.size()>=64)
                throw runtime_error("Expected one XYZ landmark per line, in mm.");
            points.push_back(p);
        }
        if(points.size()<4)throw runtime_error("Pick at least four common points on each part.");
        return points;
    }
    Pose landmarks(Capture& extra,fs::path baseFile,fs::path passFile){
        auto src=readPicks(passFile),dst=readPicks(baseFile);
        if(src.size()!=dst.size())throw runtime_error("Landmark counts differ");
        matched=int(src.size());Matches pairs;
        for(int i=0;i<matched;i++)pairs.emplace_back(i,i);
        Pose pose=rigid(src,dst,pairs);
        double ss=0;
        for(auto [i,j]:pairs){V d=pose(src[i])-dst[j];ss+=d.dot(d);}
        rms=sqrt(ss/matched);
        if(!(rms<.6))throw runtime_error("Landmarks disagree. Check point order and placement.");
        // Remove the second plate in its own coordinate system first.
        V center=meanPt(extra.world);
        M cov=M::zeros(),axes;V vals;
        for(V a:extra.world)cov+=(a-center)*(a-center).t();
        cv::eigen(cov,vals,axes);
        V n(axes(2,0),axes(2,1),axes(2,2));if(n.dot(center)>0)n=-n;
        if(sqrt(vals[2]/extra.world.size())>1)throw runtime_error("Second plate is not flat.");
        extra.samples=0;
        for(auto &f:extra.frames){
            auto reject=[&](P a){
                V q=f.pose(V(a))-center;double h=q.dot(n);
                return h<1||h>96||length(q-h*n)>64;
            };
            f.xyz.erase(remove_if(f.xyz.begin(),f.xyz.end(),reject),f.xyz.end());
            extra.samples+=int(f.xyz.size());f.flipped=true;
        }
        return pose;
    }
    int matched=0;
    double rms=0,overlap=0;
    Pose align(const Points& src,const Points& dst){
        if(src.size()>100||dst.size()>100)throw runtime_error("Unexpected marker count");
        Matches best;double loss=1e9;int tested=0;
        for(int i=0;i<int(src.size());i++)for(int j=0;j<i;j++){
            double d=length(src[i]-src[j]);if(d<30)continue;
            for(int u=0;u<int(dst.size());u++)for(int v=0;v<int(dst.size());v++){
                if(abs(length(dst[u]-dst[v])-d)>.75)continue;
                for(int k=0;k<j;k++){
                    if(length((src[j]-src[i]).cross(src[k]-src[i]))<500)continue;
                    double a=length(src[k]-src[i]),b=length(src[k]-src[j]);
                    for(int w=0;w<int(dst.size());w++){
                        if(abs(length(dst[w]-dst[u])-a)>.75||abs(length(dst[w]-dst[v])-b)>.75)continue;
                        if(++tested>12000)throw runtime_error("Ambiguous marker pattern");
                        auto p=rigid(src,dst,{{i,u},{j,v},{k,w}});
                        auto pairs=nearest(src,dst,p,1.);
                        if(pairs.size()<max(size_t(5),best.size()))continue;
                        auto fit=rigid(src,dst,pairs);
                        pairs=nearest(src,dst,fit,.8);
                        if(pairs.size()<max(size_t(5),best.size()))continue;
                        double ss=0;
                        for(auto [s,t]:pairs){V delta=fit(src[s])-dst[t];ss+=delta.dot(delta);}
                        if(pairs.size()>best.size()||ss<loss){best=move(pairs);loss=ss;}
                    }
                }
            }
        }
        matched=int(best.size());
        if(matched<5)throw runtime_error("Need five common markers. Keep plate and part attached.");
        auto p=rigid(src,dst,best);
        double ss=0;
        for(auto [i,j]:best){V d=p(src[i])-dst[j];ss+=d.dot(d);}
        rms=sqrt(ss/matched);
        if(rms>.45)throw runtime_error("Marker residual too high to combine passes.");
        return p;
    }
    void append(Capture& base,Capture extra,fs::path baseFile={},fs::path passFile={}){
        if(base.base==extra.base)throw runtime_error("Select a different capture.");
        byPart=!baseFile.empty();
        bool shifted=alignPart||upright;
        if(shifted&&(byPart||tryRefine||(alignPart&&upright)))
            throw runtime_error("Use one alignment method for the extra pass.");
        Pose p=byPart?landmarks(extra,baseFile,passFile):align(extra.world,base.world);
        V c=meanPt(base.world);M cov=M::zeros(),axes;V vals;
        for(V a:base.world)cov+=(a-c)*(a-c).t();
        cv::eigen(cov,vals,axes);
        V n(axes(2,0),axes(2,1),axes(2,2));if(n.dot(c)>0)n=-n;
        if(sqrt(vals[2]/base.world.size())>1)throw runtime_error("Add pass needs flat plate markers.");
        for(auto &f:extra.frames)f.pose={p.R*f.pose.R,p(f.pose.t)};
        auto cells=[&](const Capture& data){
            unordered_set<int> occupied;
            for(auto &f:data.frames)for(auto a:f.xyz){
                V x=f.pose(V(a))-c;double z=x.dot(n);
                if(z<2||z>96||length(x-z*n)>64)continue;
                int id=0;
                for(int j=0;j<3;j++)id=id*512+(256+int(floor(x[j]/.6)));
                occupied.insert(id);
            }
            return occupied;
        };
        auto first=cells(base);
        auto agreement=[&](){
            auto second=cells(extra);
            const auto& a=first.size()<=second.size()?first:second;
            const auto& b=first.size()<=second.size()?second:first;
            int votes=0;
            for(int v:a){
                bool found=false;
                for(int x=-1;x<=1&&!found;x++)for(int y=-1;y<=1&&!found;y++)for(int z=-1;z<=1;z++)
                    if(b.count(v+512*(512*x+y)+z)){found=true;break;}
                votes+=found;
            }
            return votes<200?0.:double(votes)/a.size();
        };
        overlap=agreement();
        if(!upright&&overlap<.35)throw runtime_error("Insufficient part overlap. Did the object move on the plate?");
        if(tryRefine||shifted){
            passfit::Check check;
            check.solve(base,extra,c,n,alignPart,upright);
            if(shifted&&!check.accepted)
                throw runtime_error("Pass kept separate. "+check.reason);
            if(check.applied){
                auto& transform=check.change;
                p={transform.R*p.R,transform(p.t)};
                for(auto& f:extra.frames){
                    // A shifted part and the support no longer have the
                    // same transform. Preserve only the original support.
                    if(shifted){
                        f.repositioned=true;
                        size_t before=f.xyz.size();
                        auto support=[&](P a){
                            V d=f.pose(V(a))-c;double height=d.dot(n);
                            return height<1.||height>96.||length(d-height*n)>64.;
                        };
                        f.xyz.erase(remove_if(f.xyz.begin(),f.xyz.end(),support),f.xyz.end());
                        extra.samples-=int(before-f.xyz.size());
                    }
                    f.pose={transform.R*f.pose.R,transform(f.pose.t)};
                }
                if(shifted){
                    double fraction=agreement();
                    if(fraction<max(upright?.55:.45,overlap-.02))
                        throw runtime_error("Pass kept separate. Occupied regions do not agree.");
                    overlap=fraction;
                }
            }
            checks.push_back(check);
        }
        base.frames.reserve(base.frames.size()+extra.frames.size());
        int pass=base.frames.back().pass+1;
        Points targets;
        if(!byPart)for(auto x:extra.world)targets.push_back(p(x));
        base.passTargets.push_back(move(targets));
        base.mixedOptics|=extra.mixedOptics||base.camera.scale!=extra.camera.scale||
                          base.camera.bias!=extra.camera.bias||
                          (base.calibrationKey&&extra.calibrationKey&&base.calibrationKey!=extra.calibrationKey);
        if(!base.calibrationKey)base.calibrationKey=extra.calibrationKey;
        base.passJournals.emplace_back();
        if(!byPart&&extra.markerModel==1&&!extra.table)
            base.passJournals.back()=move(extra.observations);
        for(auto &f:extra.frames){
            f.pass=pass;f.alignmentRms=shifted&&checks.back().applied?max(rms,checks.back().new50):rms;
            base.frames.push_back(move(f));
        }
        base.samples+=extra.samples;
        registrations.push_back(p);
    }
};
