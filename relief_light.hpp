// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"

// A view-only light for shallow ridges and lettering. Work on the indexed
// triangles so two close, disconnected walls cannot shade each other.
// The mesh positions, pick depth and exported data never change.
struct ReliefLight {
    vector<float> value;
    void build(const Cloud& p,const vector<cv::Vec3i>& faces){
        if(!value.empty()||p.empty()||faces.empty())return;
        Cloud mean=p,next(p.size());
        vector<float> mass(p.size(),1.f),edges;
        const size_t step=1+faces.size()/4096;
        for(size_t j=0;j<faces.size();j++){
            auto f=faces[j];
            for(int k:f.val)mass[k]+=3;
            if(!(j%step)){
                P a=p[f[1]]-p[f[0]];
                edges.push_back(a.dot(a));
            }
        }
        for(auto& m:mass)m=1.f/m;
        // Estimate a half-millimetre neighborhood from typical edge length.
        // Keep the cost bounded even for unusually fine imported meshes.
        auto mid=edges.begin()+edges.size()/2;
        nth_element(edges.begin(),mid,edges.end());
        int passes=clamp(cvRound(.86f/max(.01f,*mid)),1,44);
        auto diffuse=[&](auto& src,auto& dst){
            dst=src;
            for(auto f:faces){
                auto s=src[f[0]]+src[f[1]]+src[f[2]];
                for(int k:f.val)dst[k]+=s;
            }
            for(size_t i=0;i<p.size();i++)dst[i]*=mass[i];
            swap(src,dst);
        };
        for(int j=0;j<passes;j++)diffuse(mean,next);
        // Measure signed relief along the neighborhood's normal. This
        // avoids treating uneven triangle spacing as a raised mark.
        auto& normal=next;
        fill(normal.begin(),normal.end(),P{});
        for(auto f:faces){
            P a=mean[f[0]],n=(mean[f[1]]-a).cross(mean[f[2]]-a);
            for(int k:f.val)normal[k]+=n;
        }
        vector<float> low(p.size()),work(p.size());
        for(size_t i=0;i<p.size();i++){
            P n=normal[i];
            low[i]=(p[i]-mean[i]).dot(n)/sqrtf(max(1.e-18f,n.dot(n)));
        }
        value=low;
        for(int j=0;j<passes;j++)diffuse(low,work);
        for(size_t i=0;i<p.size();i++)value[i]-=.15f*low[i];
        work=value;
        diffuse(work,low);
        for(size_t i=0;i<p.size();i++){
            float c=.75f*value[i]+.25f*work[i];
            value[i]=c/sqrtf(c*c+.052f*.052f);
        }
    }
};
