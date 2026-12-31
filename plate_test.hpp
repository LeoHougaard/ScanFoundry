// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "plate.hpp"
// Offline camera model with known distances and a simulated disparity ripple.
// No camera controller is created. Synthetic observations never reach a profile.
namespace plate {
inline Reading fixture(Stereo& cam,V goal,int pitch,double sizeError,bool blank=false,bool dim=false,
                       double common=0.,double ripple=.2){
    Sample sample;
    sample.preview=cv::Mat::zeros(512,640,CV_8UC4);
    cam.image=cv::Mat(2048,1280,CV_8U,cv::Scalar(dim?20:52));
    V normal=cv::normalize(V(tan(goal[1]*CV_PI/180),tan(goal[2]*CV_PI/180),1));
    V ex=cv::normalize(V(0,1,0).cross(normal)),ey=normal.cross(ex);
    V center(0,0,goal[0]);
    V boardCenter=center+ex*52.;
    if(!blank)for(int i=-6;i<=6;i++)for(int j=-6;j<=6;j++){
        V p=(boardCenter+(ex*i+ey*j)*pitch)*(1.+sizeError);
        double l=cam.cx+cam.fx*p[0]/p[2],v=cam.cy+cam.fx*p[1]/p[2];
        double r=l-(cam.fx/p[2]-cam.offset)/cam.invBase;
        double rad=(pitch==20?1.5:3.)*cam.fx/p[2];
        for(int k=0;k<2;k++){
            if(v<rad||v>=1024-rad)continue;
            cv::Point pixel(cvRound((k?r:l)*16),cvRound((v+k*1024)*16));
            if((i%2)&&(j%2))cv::circle(cam.image,pixel,cvRound(rad*16*2.5),cv::Scalar(23),3,cv::LINE_AA,4);
            cv::circle(cam.image,pixel,cvRound(rad*16),cv::Scalar(dim?16:17),-1,cv::LINE_AA,4);
        }
    }
    for(int id=0;id<11;id++){
        double bias=common+(id%2?ripple:-ripple);
        for(int row=-72;row<=72;row++){
            V p=(boardCenter+(id-5)*13.*ex+row*ey)*(1.+sizeError);
            double z=cam.fx/(cam.fx/p[2]-bias*cam.invBase);
            sample.xyz.emplace_back(p*(z/p[2]));sample.stripe.push_back(id);
            double l=cam.cx+p[0]*cam.fx/p[2],r=l-(cam.fx/z-cam.offset)/cam.invBase;
            double v=cam.cy+p[1]*cam.fx/p[2];
            for(int k=0;k<2;k++)
                cv::circle(cam.image,{cvRound(k?r:l),cvRound(v+1024*k)},3,cv::Scalar(185),-1);
        }
    }
    cv::GaussianBlur(cam.image,cam.image,{5,5},.9);
    return measure(cam,sample);
}
// Known physical light planes. Perturb one line on one check view without
// moving the board. Fitting any of the three held-out poses would leak the
// perturbation into the fitted plane, which this test rejects.
inline double testLightPlanes(const Stereo& cam){
    vector<Reading> views;
    auto render=[&](int k,double shift){
        auto goal=goals[k];V n=cv::normalize(V(tan(goal[1]*CV_PI/180),tan(goal[2]*CV_PI/180),1));
        double d=goal[0]*n[2],ox=.5/cam.invBase;
        Sample data;
        for(int id=0;id<11;id++)for(int y=-420;y<420;y++){
            V ray((id-5)*.037+.014*y/cam.fx,y/cam.fx,1.);
            V origin(ox+(id==5?shift:0.),0.,0.);
            V p=origin+ray*((d-n.dot(origin))/n.dot(ray));
            data.xyz.emplace_back(p);data.stripe.push_back(id);
        }
        Reading r;r.light.collect(data,n,d,cam.fx,cam.invBase);return r;
    };
    for(int i=0;i<8;i++)views.push_back(render(i,0.));
    LightPlanes fit;
    fit.evaluate(views);
    if(fit.available!=11)throw runtime_error("Missing simulated laser plane");
    double worst=0;
    for(auto& line:fit.lines)for(int j=0;j<3;j++){
        if(line.counts[j]<20)throw runtime_error("Plate test has too few samples");
        worst=max(worst,sqrt(max({line.left[j],line.right[j],line.stereo[j]})/line.counts[j]));
    }
    if(worst>.001)throw runtime_error("Incorrect plane intersection");
    double expected=fit.lines[5].d;
    views[7]=render(7,.27);
    fit.evaluate(views);
    auto& changed=fit.lines[5];
    if(changed.d!=expected||changed.left[2]<changed.counts[2]||changed.right[2]<changed.counts[2]||
       changed.stereo[2]>.001)throw runtime_error("Held-out line shift was not isolated");
    for(int i=0;i<5;i++)views[i].light=LightView{};
    fit.evaluate(views);
    if(fit.available)throw runtime_error("Missing training poses accepted");
    return worst;
}
inline string testRoutine(const fs::path& dir){
    Stereo cam(dir);
    double maxPlaneError=testLightPlanes(cam);
    cv::Mat preview=cv::Mat::zeros(512,640,CV_8UC4);
    Routine check;
    auto missing=fixture(cam,goals[0],20,0,true);
    if(missing.reason.empty())throw runtime_error("Blank frame accepted");
    auto dim=fixture(cam,goals[0],20,0,false,true);
    if(!dim.reason.empty())throw runtime_error("Low-contrast grid rejected. "+dim.reason);
    if(fixture(cam,goals[0],23,0).reason.empty())throw runtime_error("Wrong spacing accepted");
    auto initial=fixture(cam,goals[0],20,0);
    check.update(initial,0,preview);
    initial.z+=3;check.update(initial,.15,preview);
    if(!check.hold.empty())throw runtime_error("Motion did not reset hold");
    double before=0,after=0;
    double worstShift=0,worstCheck=0;
    for(int pitch:{20,25}){
        Routine run;
        double now=0;
        for(auto goal:goals){
            auto view=fixture(cam,goal,pitch,.003);
            if(view.pitch!=pitch||!view.reason.empty())
                throw runtime_error("Grid "+to_string(pitch)+" not detected at "+fmt(goal[0])+" mm. "+view.reason+" dots "+to_string(view.count));
            size_t step=run.views.size();
            for(int i=0;i<14&&step==run.views.size();i++){run.update(view,now,preview);now+=.1;}
            if(run.views.size()==step)throw runtime_error("Did not advance. "+run.guidance);
        }
        run.evaluate(Correction{});
        if(!run.offer||run.after>.06||run.before<.2||run.lineAfter>.04||run.lineBefore<.14)
            throw runtime_error("Holdout test failed "+fmt(run.before,4)+" "+fmt(run.after,4)+" "+fmt(run.lineAfter,4));
        before=run.before;after=run.after;
        Routine direction;direction.views=run.views;
        direction.views[6].spansXY={1.005,1.001};
        direction.evaluate(Correction{});
        if(!direction.directionConflict||direction.offer)throw runtime_error("Unequal grid directions accepted");
        Routine badDepth;badDepth.views=run.views;
        for(auto& view:badDepth.views)view.reference.bias.fill(.60);
        badDepth.evaluate(Correction{});
        if(!badDepth.depth.available||badDepth.offer)throw runtime_error("Large laser-to-grid offset accepted");
        Routine conflict;conflict.views=run.views;
        for(int i=5;i<8;i++){conflict.views[i].ratio=.997;conflict.views[i].bias.fill(0);}
        conflict.evaluate(Correction{});
        if(conflict.offer)throw runtime_error("Contradictory holdout accepted");
        // A constant shift is invisible to a plane fitted to the stripes.
        // Recover it using only the dots, for both signs and both plates.
        for(double drift:{-.28,0.,.28}){
            Routine test;
            for(auto goal:goals){
                auto view=fixture(cam,goal,pitch,0.,false,false,drift,0.);
                if(!view.reason.empty())throw runtime_error("Missing test plate. "+view.reason);
                test.views.push_back(Routine::combine(vector<Reading>(9,view)));
            }
            test.evaluate(Correction{});
            double delta=abs(test.candidate.common-drift);
            if(!test.depth.available || test.depth.improved!=(drift!=0.) || delta>.045 ||
               test.depth.after>.065 || test.offer!=(drift!=0.))
                throw runtime_error("Dot-plane test failed "+test.json());
            worstShift=max(worstShift,delta);worstCheck=max(worstCheck,test.depth.after);
            if(!drift)continue;
            Correction corrected=test.candidate;
            test.evaluate(corrected);
            if(test.offer || test.candidate.common!=corrected.common)
                throw runtime_error("Repeated plate check changed a good correction");
            auto good=test.views;
            test.views[7].reference.bias.fill(-drift);
            test.evaluate(Correction{});
            if(test.offer)throw runtime_error("Inconsistent verification depth accepted");
            test.views=good;
            test.views[1].reference.bias.fill(-drift);
            test.evaluate(Correction{});
            if(test.offer)throw runtime_error("Inconsistent fit depth accepted");
            test.views=good;
            test.views[6].reference=DepthReference{};
            test.evaluate(Correction{});
            if(test.offer||test.depth.available)throw runtime_error("Unobserved verification depth accepted");
        }
    }
    return "{\"ok\":true,\"synthetic\":true,\"pitches_mm\":[20,25],\"before\":"+fmt(before,5)+",\"after\":"+fmt(after,5)+
        ",\"tested_laser_planes\":11,\"worst_plane_rms_mm\":"+fmt(maxPlaneError,8)+
        ",\"worst_common_error_px\":"+fmt(worstShift,5)+",\"worst_depth_rms_px\":"+fmt(worstCheck,5)+"}";
}
}
