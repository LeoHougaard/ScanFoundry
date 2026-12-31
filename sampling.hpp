// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"

// The recorder bounds each frame to protect tracking throughput and memory.
// For centred parts, a bright plate can otherwise consume most of the budget.
inline bool sampleFrame(Cloud& xyz,const Points& dots,bool preferPart,bool autoPlate=false){
    constexpr size_t limit=1550;
    size_t n=xyz.size();
    if(n<=limit)return false;
    Tracker plane;
    if((preferPart||autoPlate) && dots.size()>=5 && dots.size()<=24)plane.seed(dots);
    if(plane.flat && -plane.normal.dot(plane.center)>40){
        vector<unsigned char> above(n);
        size_t high=0;
        int sectors[4]={},raised=0,support=0;
        V u=cv::normalize(plane.normal.cross(V(0,1,0))),v=plane.normal.cross(u);
        for(size_t i=0;i<n;i++){
            V d=V(xyz[i])-plane.center;
            double z=plane.normal.dot(d);
            high+=above[i]=z>.65&&(autoPlate||z<=98);
            if(autoPlate){
                double radial=d.dot(d)-z*z;
                if(z>=-1.7&&z<=.65&&radial>12*12&&radial<96*96){
                    sectors[int(d.dot(u)>0)+2*int(d.dot(v)>0)]++;support++;
                }
                if(z>2&&radial<96*96)raised++;
            }
        }
        // In Everyday mode, coplanar markers can also be attached to
        // the object. Redistribute the budget only with measured support
        // around the pattern AND a substantial raised surface.
        bool eligible=!autoPlate||(raised>=48&&support>=40&&
            count_if(begin(sectors),end(sectors),[](int k){return k>=8;})>=3);
        // Leave one fifth of the budget for the support, unless uniform
        // selection would keep even more part samples. Preserve row order.
        size_t part=min(high,max((high*limit+n-1)/n,limit*4/5));
        if(eligible&&part>high*limit/n && part<limit){
            size_t count[]={n-high,high},quota[]={limit-part,part};
            size_t rank[2]{},picked[2]{},out=0;
            for(size_t i=0;i<n;i++){
                int g=above[i];
                if(rank[g]++!=picked[g]*count[g]/quota[g])continue;
                xyz[out++]=xyz[i];picked[g]++;
            }
            xyz.resize(out);
            return true;
        }
    }
    for(size_t i=0;i<limit;i++)xyz[i]=xyz[i*n/limit];
    xyz.resize(limit);
    return false;
}
