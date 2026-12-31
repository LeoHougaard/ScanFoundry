// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"

// Display only. Use the projection of the sampling pitch to size each mark,
// then choose one real sample in each small screen tile. The grid never
// moves a return, creates a point or changes the saved cloud.
struct FrontLayer {
    enum Ink {CloudPoint,Preview,Gold,Blue};
    struct Hit {
        float x,y,z,radius,score;
        cv::Vec4b color;
        Ink ink;
    };
    vector<Hit> hits;
    cv::Mat nearest,expanded,closed,priority,owner;
    optional<P> orbitTarget;
    int width=0,height=0,tile=0;
    float step=0;
    size_t occluded=0,drawn=0,blue=0,gold=0;
    static float radius(float projectedSpacing,Ink ink){
        // These are actual framebuffer pixels, independent of UI text DPI.
        // Even at maximum zoom a sample should still look like a point.
        float r=clamp(.52f+.138f*projectedSpacing,.86f,2.12f);
        if(ink==Gold)return r*.54f;
        if(ink==Preview)return min(r,.94f);
        if(ink==CloudPoint)return min(r,1.90f);
        return r;
    }
    void begin(int w,int h,double pixelsPerMM,double spacing=.65){
        width=w;height=h;tile=clamp(cvRound(pixelsPerMM*.55),2,15);
        hits.clear();occluded=drawn=blue=gold=0;orbitTarget.reset();
        nearest.create((h+tile-1)/tile,(w+tile-1)/tile,CV_32F);
        nearest.setTo(1.e6);
        // The size varies continuously with zoom. Rays measured at the
        // same depth compete in screen space instead of stacking opacity.
        step=1.f/clamp(2.1f+.32f*float(spacing*pixelsPerMM),2.55f,5.8f);
        owner.create(cvCeil(h*step)+1,cvCeil(w*step)+1,CV_32S);
        owner.setTo(-1);
    }
    void add(float x,float y,float z,cv::Vec4b c,float projectedSpacing,Ink ink=CloudPoint){
        if(!(x>=0&&y>=0&&x<width&&y<height&&isfinite(z)))return;
        auto& d=nearest.at<float>(int(y)/tile,int(x)/tile);
        d=min(d,z);
        float u=x*step,v=y*step;
        int ix=int(u),iy=int(v);
        int& slot=owner.at<int>(iy,ix);
        float dx=u-ix-.5f,dy=v-iy-.5f;
        // Prefer a blue sample to a tentative sample on the same sheet,
        // but never let a far blue surface overwrite a nearer one.
        float score=z+(ink==Gold?.32f:0.f)+.16f*(dx*dx+dy*dy);
        Hit h{x,y,z,radius(projectedSpacing,ink),score,c,ink};
        if(slot<0){
            slot=int(hits.size());hits.push_back(h);
        }else if(score<hits[slot].score)hits[slot]=h;
    }
    void paint(cv::Mat& image,cv::Vec4b background={32,24,18,255}){
        if(hits.empty())return;
        // Close only narrow gaps in the front envelope, never in the image.
        cv::erode(nearest,expanded,cv::Mat());
        cv::dilate(expanded,closed,cv::Mat());
        priority.create(height,width,CV_32F);priority.setTo(1.e6);
        float best=1.e20f;
        for(const auto& q:hits){
            if(q.z>closed.at<float>(int(q.y)/tile,int(q.x)/tile)+2.4f){occluded++;continue;}
            drawn++;blue+=q.ink==Blue;gold+=q.ink==Gold;
            // Keep physical depth independent of the paint priority.
            float cx=q.x-.5f*width,cy=q.y-.5f*height,d=cx*cx+cy*cy;
            if(d<best){best=d;orbitTarget=P(q.x,q.y,q.z);}
            float extent=q.radius+.5f;
            int l=max(0,cvCeil(q.x-extent)),r=min(width-1,cvFloor(q.x+extent));
            int top=max(0,cvCeil(q.y-extent)),bot=min(height-1,cvFloor(q.y+extent));
            for(int y=top;y<=bot;y++){
                auto dst=image.ptr<cv::Vec4b>(y);
                auto row=priority.ptr<float>(y);
                float dy=y-q.y;
                for(int x=l;x<=r;x++){
                    float dx=x-q.x,d2=dx*dx+dy*dy;
                    if(d2>=extent*extent)continue;
                    float alpha=min(1.f,extent-sqrtf(d2));
                    float key=q.score+.18f*(1.f-alpha);
                    if(key>=row[x])continue;
                    row[x]=key;
                    // Resolve against the background, never another dot.
                    if(q.ink==Gold)alpha*=.85f;
                    if(alpha>=1){dst[x]=q.color;continue;}
                    for(int ch=0;ch<3;ch++)
                        dst[x][ch]=uchar(background[ch]+(q.color[ch]-background[ch])*alpha+.5f);
                    dst[x][3]=255;
                }
            }
        }
    }
};
