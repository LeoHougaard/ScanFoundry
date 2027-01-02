// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "range_fit.hpp"
#include "stereo_bundle.hpp"

namespace optical {
// A reconstruction owns these buffers. Neither the journal nor the
// acquired camera-space data, calibration and coverage map are rewritten.
struct Reconstruction {
    using Hit=cv::Vec4f;
    Model model;
    Bundle bundle;
    RangeFit ranges;
    bool enabled=true,recognized=false,aligned=false,surface=false;
    string note="Recorded stereo";
    double seconds=0;
    bool applied()const{return aligned||ranges.adjusted>0||ranges.verifiedVertices>0;}
    string json()const{
        ostringstream s;
        s<<"{\"active\":"<<(applied()?"true":"false")
         <<",\"product\":"<<quoted(surface?"mesh":"points")
         <<",\"recognized\":"<<(recognized?"true":"false")<<",\"reason\":"<<quoted(note)
         <<",\"aligned_passes\":"<<bundle.passes<<",\"anchored_passes\":"<<bundle.anchored
         <<",\"adjusted_frames\":"<<(aligned?bundle.moved:0)<<",\"marker_checks\":"<<bundle.checks;
        if(bundle.checks>=60)
            s<<",\"marker_median_px\":["<<bundle.oldPx<<","<<bundle.newPx
             <<"],\"marker_median_mm\":["<<bundle.oldMm<<","<<bundle.newMm
             <<"],\"marker_p90_px\":["<<bundle.tailPx<<","<<bundle.nextPx
             <<"],\"marker_p90_mm\":["<<bundle.tailMm<<","<<bundle.nextMm<<"]";
        s<<",\"pose_bound_mm\":"<<(aligned?bundle.bound:0)
         <<",\"eligible\":"<<ranges.eligible<<",\"well_tracked_frames\":"<<ranges.stableFrames;
        if(surface)s<<",\"verified_vertices\":"<<ranges.verifiedVertices
                    <<",\"local_fit_vertices\":"<<ranges.localVertices
                    <<",\"fine_scale_vertices\":"<<ranges.fineVertices
                    <<",\"curve_checks\":"<<ranges.checkedCurves;
        else s<<",\"adjusted\":"<<ranges.adjusted<<",\"unsupported\":"<<ranges.unsupported
              <<",\"mean_displacement_mm\":"<<ranges.mean<<",\"max_displacement_mm\":"<<ranges.largest;
        s<<",\"seconds\":"<<seconds<<"}";
        return s.str();
    }
    void cameras(const vector<Hit>& samples,vector<Hit>& poses,const Capture& cap,
                 const M& grid,V origin,V lo,V hi,const fs::path& dir){
        if(!enabled)return;
        note="Too few observations";
        if(samples.size()<500||cap.frames.size()<8)return;
        if(samples.size()>RangeFit::limit){note="Large scene, kept recorded depth";return;}
        double begin=nowSec();
        // A copied archive must remain usable even if its original
        // calibration file has been removed or is no longer readable.
        try{
            if(!model.load(dir,cap)||!model.recognizes(samples)){
                note="No matching stereo calibration";return;
            }
        }catch(const cv::Exception&){
            note="Unreadable stereo calibration";return;
        }catch(const runtime_error&){
            note="Unavailable stereo calibration";return;
        }
        recognized=true;
        V pivot=(lo+hi)*.5;
        double radius=length(hi-lo)*.5;
        if(radius>=4&&bundle.proposePasses(model,cap,grid,origin,pivot,radius)){
            for(int i=0;i<int(cap.frames.size());i++){
                auto& f=cap.frames[i];auto& q=bundle.corrections[i];
                M R=q.R*grid*f.pose.R;V t=q(grid*(f.pose.t-origin));
                for(int j=0;j<3;j++)
                    poses[3*i+j]=Hit(float(R(j,0)),float(R(j,1)),float(R(j,2)),float(t[j]));
            }
            aligned=true;
        }
        seconds+=nowSec()-begin;
    }
    void depths(vector<Hit>& samples,const vector<Hit>& poses,const Capture& cap,bool forMesh=false){
        surface=forMesh;
        if(!recognized)return;
        double begin=nowSec();
        ranges.width=forMesh?1.26f:.8f;
        ranges.prepare(model,samples,poses,cap.frames);
        if(!forMesh){ranges.adjustPoints(model,samples);ranges.checkSpacing();}
        else{
            vector<RangeFit::Instrument>().swap(ranges.optics);
            vector<float>().swap(ranges.weights);
        }
        if(ranges.adjusted)note=aligned?"Stereo markers and multi-view depth":"Multi-view depth";
        else if(aligned)note="Stereo markers only";
        else if(ranges.trackingWeak)note="Too few well-tracked views";
        else note="Insufficient independent stereo evidence";
        seconds+=nowSec()-begin;
    }
    void release(){
        if(ranges.verifiedVertices)note=aligned?"Stereo markers and multi-view surface":"Multi-view surface";
        ranges.release();
        vector<Pose>().swap(bundle.corrections);
    }
};
}
