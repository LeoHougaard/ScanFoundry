// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "store.hpp"

// Invert the same rectified stereo geometry used in Stereo::xyz. A saved
// sample represents a left peak, a right peak and one *shared* camera row.
// A mesh vertex or an arbitrary XYZ input is not a stereo measurement.
namespace optical {
struct Model {
    double fx=0,baseline=0,cx=0,cy=0,rightOffset=0;
    double sheet[11][5][6]{};
    array<double,11> bias{};
    bool load(const fs::path& dir,const Capture& cap){
        auto path=dir/"calibration.json";
        if(cap.mixedOptics||!fs::exists(path)||!cap.camera.valid())return false;
        if(cap.calibrationKey&&cap.calibrationKey!=Correction::key(dir))return false;
        cv::FileStorage db(path.string(),cv::FileStorage::READ);
        if(!db.isOpened())return false;
        auto Q=db["Q"],lines=db["lines"];
        // Stereo::stripes uses the first eleven left-to-right mappings.
        // Factory files can also contain their right-to-left counterparts.
        if(Q.size()!=4||lines.size()<11)return false;
        for(int i=0;i<4;i++)if(Q[i].size()!=4)return false;
        fx=double(Q[2][3]);baseline=1./double(Q[3][2]);
        cx=-double(Q[0][3]);cy=-double(Q[1][3]);rightOffset=baseline*double(Q[3][3]);
        if(!(abs(fx-1622)<.5&&baseline>90&&baseline<125&&cx>0&&cx<1280&&
             cy>0&&cy<1024&&rightOffset>0&&rightOffset<1200))return false;
        baseline*=cap.camera.scale;bias=cap.camera.bias;
        for(int i=0;i<11;i++){
            auto line=lines[i];
            if(line.size()!=5)return false;
            for(int j=0;j<5;j++){
                auto band=line[j];
                if(band.size()!=8)return false;
                for(int k=0;k<6;k++){
                    double v=double(band[k+2]);
                    if(!isfinite(v))return false;
                    sheet[i][j][k]=v;
                }
            }
        }
        return true;
    }
    struct Match {
        int line=-1;
        float error=2,pivot=0;
    };
    Match match(P p)const{
        Match best;
        if(!(p[2]>=190&&p[2]<=410))return best;
        double k=fx/p[2],x=cx+p[0]*k,y=cy+p[1]*k,r=x+rightOffset-baseline*k;
        if(!(x>0&&x<1280&&y>0&&y<1023&&r>0&&r<1280))return best;
        int row=int(y+.5);
        if(abs(row-y)>.003)return best;
        for(int i=0;i<11;i++){
            auto c=sheet[i][5*row/1024];
            double a=c[0]*x+c[1]*y+c[3];
            double residual=r+bias[i]-((a*x+(c[2]*y+c[4])*y+c[5])-1.3);
            if(abs(residual)>=abs(best.error))continue;
            // dr/dl for this particular emitter, row and left image coordinate.
            // A disparity change dl-dr is shared between both eyes in this
            // ratio. The resulting ray keeps the observed laser sheet error
            // fixed to first order, including the off-center emitters.
            double slope=a+c[0]*x;
            if(slope<-.2&&slope>-4)
                best={i,float(residual),float(baseline/(1.-slope))};
        }
        if(abs(best.error)>1.38f)best.line=-1;
        return best;
    }
    bool recognizes(const vector<cv::Vec4f>& samples)const{
        if(samples.size()<400||!fx)return false;
        int total=0,good=0;
        for(size_t i=0;i<samples.size();i+=max<size_t>(1,samples.size()/1024)){
            auto p=samples[i];
            good+=match({p[0],p[1],p[2]}).line>=0;total++;
        }
        return good>=.975*total;
    }
};
}
