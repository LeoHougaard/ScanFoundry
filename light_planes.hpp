// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "stereo.hpp"

namespace plate {
// The laser emitters supply an independent geometric constraint. Retain
// binned factory stereo samples and the dot plane from one actual image
// pair per pose. Keep all observations from that frame together. Mixing
// dot planes and stripes across frames introduces hand motion as an error.
struct LightView {
    V n{};
    double d=0,baseline=0;
    array<Points,11> rows;
    void collect(const Sample& s,V normal,double distance,double fx,double invBase){
        if(!(distance>0&&invBase>0)||s.xyz.size()!=s.stripe.size())return;
        n=normal;d=distance;baseline=1./invBase;
        // At most one centroid every 32 camera rows. Pixels on bright
        // portions of the same stripe must not dominate a plane fit.
        struct Bin {V sum{};int count=0;};
        array<array<Bin,34>,11> bins{};
        for(size_t i=0;i<s.xyz.size();i++){
            int id=s.stripe[i];V p=s.xyz[i];
            if(id<0||id>=11||p[2]<=0||abs(n.dot(p)-d)>=1.)continue;
            int row=clamp(int(floor((fx*p[1]/p[2]+544.)/32.)),0,33);
            auto& b=bins[id][row];b.sum+=p;b.count++;
        }
        for(int id=0;id<11;id++){
            rows[id].clear();
            for(auto& b:bins[id])if(b.count>=4)rows[id].push_back(b.sum*(1./b.count));
        }
    }
    void json(ostream& out)const{
        if(!d){out<<"null";return;}
        out<<setprecision(11)<<"{\"dot_plane\":["<<n[0]<<","<<n[1]<<","<<n[2]<<","<<d
           <<"],\"baseline_mm\":"<<baseline<<",\"stripe_bins_mm\":[";
        for(int id=0;id<11;id++){
            out<<(id?",":"")<<"[";
            for(size_t i=0;i<rows[id].size();i++){
                auto& p=rows[id][i];
                out<<(i?",":"")<<"["<<p[0]<<","<<p[1]<<","<<p[2]<<"]";
            }
            out<<"]";
        }
        out<<"]}"<<setprecision(9);
    }
};

// Independent diagnostic only. A real laser sheet need not be perfectly
// planar. No quantity in this class is used to correct exported geometry.
struct LightPlanes {
    struct Model {
        V n{};
        double d=0,fitRms=0;
        int poses=0,tests=0;
        array<double,3> stereo{},left{},right{};
        array<int,3> counts{};
        // Fit the left rays intersected with each measured dot plane.
        // Normalize each board pose to unit total weight. A Huber pass
        // limits the influence of a reflection or a damaged dot.
        template<class Views>
        bool fit(const Views& views,int id){
            struct Site {V p;double w;};
            vector<Site> sites;
            for(int i=0;i<5;i++){
                auto& a=views[i].light;
                if(!a.d||a.rows[id].size()<5)continue;
                poses++;
                for(auto p:a.rows[id]){
                    double q=a.n.dot(p);
                    if(q>0)sites.push_back({p*(a.d/q),1./a.rows[id].size()});
                }
            }
            if(poses<3||sites.size()<24)return false;
            for(int pass=0;pass<4;pass++){
                V center{},vals;M cov=M::zeros(),axes;
                double sum=0;
                auto weight=[&](const Site& s){
                    double error=pass?abs(n.dot(s.p)-d):0.;
                    return s.w*(.12/max(.12,error));
                };
                for(auto& s:sites){double w=weight(s);center+=s.p*w;sum+=w;}
                if(!(sum>0))return false;
                center*=1/sum;
                for(auto& s:sites){V v=s.p-center;cov+=weight(s)*(v*v.t());}
                if(!cv::eigen(cov*(1./sum),vals,axes)||vals[1]<80)return false;
                n={axes(2,0),axes(2,1),axes(2,2)};
                if(n[0]<0)n=-n;
                d=n.dot(center);fitRms=sqrt(max(0.,vals[2]));
            }
            // The model only sees the first five poses. For every later
            // view, compare the binocular estimate and both single-ray
            // intersections with the same independently measured dot plane.
            for(int j=0;j<3;j++){
                auto& a=views[j+5].light;
                if(!a.d||a.rows[id].size()<5)continue;
                V eye(a.baseline,0.,0.);
                for(auto p:a.rows[id]){
                    double l=n.dot(p),r=n.dot(p-eye);
                    if(min(abs(l),abs(r))<.025*p[2])continue;
                    V pl=p*(d/l),pr=eye+(p-eye)*((d-n.dot(eye))/r);
                    auto square=[&](V x){double e=a.n.dot(x)-a.d;return e*e;};
                    stereo[j]+=square(p);left[j]+=square(pl);right[j]+=square(pr);
                    counts[j]++;
                }
                if(counts[j]>=5)tests++;
            }
            return tests>=2;
        }
    };
    array<Model,11> lines;
    array<bool,11> valid{};
    int available=0;
    template<class Views>
    void evaluate(const Views& views){
        *this=LightPlanes{};
        if(views.size()!=8)return;
        for(int j=0;j<11;j++)if(lines[j].fit(views,j)){valid[j]=true;available++;}
    }
    void json(ostream& out)const{
        out<<"{\"diagnostic_only\":true,\"tested_lines\":"<<available<<",\"lines\":[";
        for(int id=0;id<11;id++){
            auto& m=lines[id];
            if(id)out<<",";
            if(!valid[id]){out<<"null";continue;}
            out<<"{\"plane\":["<<m.n[0]<<","<<m.n[1]<<","<<m.n[2]<<","<<m.d
               <<"],\"fit_views\":"<<m.poses<<",\"fit_rms_mm\":"<<m.fitRms<<",\"checks\":[";
            for(int i=0;i<3;i++){
                if(i)out<<",";
                int count=m.counts[i];
                if(count<5){out<<"null";continue;}
                out<<"{\"bins\":"<<count<<",\"stereo_rms_mm\":"<<sqrt(m.stereo[i]/count)
                   <<",\"left_rms_mm\":"<<sqrt(m.left[i]/count)
                   <<",\"right_rms_mm\":"<<sqrt(m.right[i]/count)<<"}";
            }
            out<<"]}";
        }
        out<<"]}";
    }
};
} // namespace plate
