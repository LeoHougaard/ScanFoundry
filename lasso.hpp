// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "navigation.hpp"
#include "store.hpp"

// Positions are viewport pixels, relative to the current orthographic camera.
// Retain the exact camera-space samples so undo also restores frame ordering.
struct ScanLasso {
    struct Cut {
        vector<int> index,lengths;
        Cloud removed;
    };
    vector<Cut> history;
    vector<cv::Point> path;
    cv::Mat1b mask;
    bool active=false,drawing=false;
    bool selected()const{return !mask.empty();}
    void clear(){drawing=false;path.clear();mask.release();}
    void exit(){active=false;clear();}
    void extend(int x,int y,int w,int h){
        cv::Point p(clamp(x,0,w-1),clamp(y,0,h-1));
        if(path.empty()||cv::norm(path.back()-p)>=2)path.push_back(p);
    }
    void finish(int w,int h){
        drawing=false;
        if(path.size()<3||abs(cv::contourArea(path))<10){clear();return;}
        mask=cv::Mat1b::zeros(h,w);
        cv::fillPoly(mask,vector<vector<cv::Point>>{path},cv::Scalar(255));
    }
    int erase(Capture& scan,const View3D& camera,V origin){
        if(!selected())return 0;
        int w=mask.cols,h=mask.rows;
        double scale=camera.scale(w,h);
        V offset=camera.offset(w,h);
        Cut cut;
        int sample=0;
        for(auto& frame:scan.frames){
            M r=camera.R*frame.pose.R*scale;
            V t=offset+camera.R*(frame.pose.t-origin)*scale;
            for(P p:frame.xyz){
                V pixel=r*V(p)+t;
                int x=cvFloor(pixel[0]),y=cvFloor(pixel[1]);
                if(unsigned(x)<unsigned(w)&&unsigned(y)<unsigned(h)&&mask(y,x)){
                    cut.index.push_back(sample);
                    cut.removed.push_back(p);
                }
                sample++;
            }
        }
        if(cut.index.empty())return 0;
        if(int(cut.index.size())>=sample)throw runtime_error("Selection covers the entire scan. Draw a smaller loop.");
        cut.lengths.reserve(scan.frames.size());
        history.push_back(move(cut));
        auto& ids=history.back().index;
        sample=0;size_t next=0;
        for(auto& frame:scan.frames){
            size_t keep=0;
            for(auto p:frame.xyz){
                if(next<ids.size()&&ids[next]==sample)next++;
                else frame.xyz[keep++]=p;
                sample++;
            }
            history.back().lengths.push_back(int(frame.xyz.size()));
            frame.xyz.resize(keep);
        }
        scan.samples-=int(next);
        return int(next);
    }
    void undo(Capture& scan){
        if(history.empty())return;
        auto& cut=history.back();
        int sample=0;size_t next=0;
        for(size_t i=0;i<cut.lengths.size();i++){
            auto& row=scan.frames[i].xyz;
            int end=sample+cut.lengths[i];
            size_t start=next;
            while(next<cut.index.size()&&cut.index[next]<end)next++;
            size_t after=next;
            int src=int(row.size());row.resize(cut.lengths[i]);
            for(int k=cut.lengths[i]-1;k>=0;k--){
                if(next>start&&cut.index[next-1]==sample+k)row[k]=cut.removed[--next];
                else row[k]=row[--src];
            }
            next=after;
            sample=end;
        }
        scan.samples+=int(cut.removed.size());history.pop_back();
    }
};
