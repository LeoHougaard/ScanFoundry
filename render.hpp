// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// CPU fallback for two-sided orthographic shading of the exported faces.
#include "mesh_display.hpp"
inline bool drawEdgeProfile(cv::Mat& scene,const Cloud& vertices,
                            const vector<cv::Vec3i>& faces,const M& R,double scale,V offset){
    vector<cv::Point> projection;projection.reserve(vertices.size());
    for(auto p:vertices){
        V q=R*V(p)*scale+offset;
        projection.emplace_back(cvRound(q[0]),cvRound(q[1]));
    }
    bool drew=false;
    for(auto f:faces)for(int i=0;i<3;i++){
        auto a=projection[f[i]],b=projection[f[(i+1)%3]];
        if(!cv::clipLine(scene.size(),a,b))continue;
        cv::line(scene,a,b,{238,201,147,255},2);
        drew=true;
    }
    return drew;
}
inline void drawMesh(cv::Mat& scene,cv::Mat& depth,const Cloud& vertices,
                     const vector<cv::Vec3i>& faces,const M& R,double scale,V offset,const ReliefLight* relief=nullptr){
    int w=scene.cols,h=scene.rows;
    Cloud v;v.reserve(vertices.size());
    for(P p:vertices)v.emplace_back(R*V(p)*scale+offset);
    for(auto f:faces){
        P a=v[f[0]],b=v[f[1]],c=v[f[2]],u=b-a,t=c-a,n=u.cross(t);
        if(abs(n[2])<1e-5)continue;
        float inv=1.f/n[2];
        float light=abs(n.dot(P(-.38f,-.52f,-.76f)))/sqrt(n.dot(n));
        int l=clamp(int(68+185*light),60,255);
        cv::Vec4b color(l,l*95/100,l*70/100,255);
        int x0=max(0,int(floor(min({a[0],b[0],c[0]}))));
        int x1=min(w-1,int(ceil(max({a[0],b[0],c[0]}))));
        int y0=max(0,int(floor(min({a[1],b[1],c[1]}))));
        int y1=min(h-1,int(ceil(max({a[1],b[1],c[1]}))));
        for(int y=y0;y<=y1;y++)for(int x=x0;x<=x1;x++){
            float dx=x+.5f-a[0],dy=y+.5f-a[1];
            float s=(dx*t[1]-dy*t[0])*inv,r=(u[0]*dy-u[1]*dx)*inv;
            if(s<0||r<0||s+r>1)continue;
            float z=a[2]+s*u[2]+r*t[2];
            float &d=depth.at<float>(y,x);
            if(z<d){
                d=z;
                if(relief){
                    auto& values=relief->value;
                    float h=values[f[0]]*(1-s-r)+values[f[1]]*s+values[f[2]]*r;
                    int k=clamp(cvRound(255*(.36f+.32f*light+(n[2]>0?-.395f:.395f)*h)),20,255);
                    scene.at<cv::Vec4b>(y,x)={uchar(k),uchar(k*.96f),uchar(k*.9f),255};
                }else scene.at<cv::Vec4b>(y,x)=color;
            }
        }
    }
}
