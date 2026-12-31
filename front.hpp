// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"

// A point that falls between two samples on the near side should not
// paint the far side through the gap. Use a front envelope only to reject
// hidden points. It never adds a measurement or paints an unsupported pixel.
struct FrontLayer {
    struct Hit {int x,y;float z;cv::Vec4b color;int radius;};
    vector<Hit> hits;
    cv::Mat nearest,expanded,closed,zbuffer;
    int width=0,height=0,tile=0;
    size_t occluded=0,drawn=0;
    void begin(int w,int h,double pixelsPerMM){
        width=w;height=h;tile=clamp(cvRound(pixelsPerMM*.55),2,15);
        hits.clear();occluded=drawn=0;
        nearest.create((h+tile-1)/tile,(w+tile-1)/tile,CV_32F);
        nearest.setTo(1.e6);
    }
    void add(int x,int y,float z,cv::Vec4b c,int r){
        if(x<r||y<r||x>=width-r||y>=height-r||!isfinite(z))return;
        auto& q=nearest.at<float>(y/tile,x/tile);
        q=min(q,z);
        hits.push_back({x,y,z,c,r});
    }
    void paint(cv::Mat& image){
        if(hits.empty())return;
        // Close holes no wider than a few adjacent samples. Dilating
        // afterwards preserves real silhouettes and wider openings.
        cv::erode(nearest,expanded,cv::Mat());
        cv::dilate(expanded,closed,cv::Mat());
        zbuffer.create(height,width,CV_32F);zbuffer.setTo(1.e6);
        for(const auto& q:hits){
            int x=q.x,y=q.y,r=q.radius;
            if(q.z>closed.at<float>(y/tile,x/tile)+2.4f){occluded++;continue;}
            drawn++;
            for(int j=-r;j<=r;j++){
                auto dst=image.ptr<cv::Vec4b>(y+j)+x;
                auto row=zbuffer.ptr<float>(y+j)+x;
                for(int i=-r;i<=r;i++){
                    if(i*i+j*j>r*r+r/2||q.z>=row[i])continue;
                    row[i]=q.z;dst[i]=q.color;
                }
            }
        }
    }
};
