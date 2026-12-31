// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "stereo.hpp"
#include "turntable.hpp"

namespace target {
// Generate an image independently of the estimator. The boundary has a
// random blur, sensor noise, brightness gradient and occasional laser flare.
inline string test(const fs::path& dir){
    Stereo cam(dir);
    cv::RNG rng(93873);
    vector<double> original,updated;
    int refined=0;
    constexpr int trials=1000;
    for(int i=0;i<trials;i++){
        cv::Mat image(80,80,CV_8U);
        double x0=rng.uniform(39.,41.),y0=rng.uniform(39.,41.);
        double h=rng.uniform(11.,23.),w=h*rng.uniform(.5,1.);
        double angle=rng.uniform(0.,CV_PI),s=sin(angle),c=cos(angle);
        double amp=rng.uniform(26.,120.),blur=rng.uniform(.55,1.35);
        double slope=rng.uniform(-.35,.35),stripe=rng.uniform(-h,h);
        for(int y=0;y<image.rows;y++)for(int x=0;x<image.cols;x++){
            double dx=x-x0,dy=y-y0,q=(c*dx+s*dy)/w,r=(-s*dx+c*dy)/h;
            double distance=(sqrt(q*q+r*r)-1)*w;
            double v=17.+amp*(1+slope*q)*.5*erfc(distance/(blur*sqrt(2.)));
            if(i%4==0 && abs(dx+.12*dy-stripe)<1.5)v+=50;
            image.at<uchar>(y,x)=cv::saturate_cast<uchar>(v+rng.gaussian(2.4));
        }
        vector<cv::RotatedRect> shapes;
        auto candidates=cam.dots(image,shapes);
        if(candidates.size()!=1)continue;
        V p=candidates[0];
        original.push_back(hypot(p[0]-x0,p[1]-y0));
        refined+=refine(image,shapes[0],p);
        updated.push_back(hypot(p[0]-x0,p[1]-y0));
    }
    V atEdge(3,3,30);
    if(refine(cv::Mat::zeros(32,32,CV_8U),{{3.f,3.f},{20.f,30.f},10.f},atEdge) ||
       refine(cv::Mat::zeros(64,64,CV_8U),{{32.f,32.f},{20.f,30.f},10.f},atEdge) ||
       atEdge!=V(3,3,30))throw runtime_error("Invalid marker boundary accepted");
    if(original.size()<800||refined<750)throw runtime_error("Too few marker fixtures");
    sort(original.begin(),original.end());sort(updated.begin(),updated.end());
    auto i=original.size()*95/100;
    if(median(updated)>=.8*median(original)||updated[i]>=original[i])
        throw runtime_error("Marker edge regression");
    // Independently project the full circle outline, refit two ellipses
    // and check the recovered centre over changing depths and orientations.
    double uncorrected=0,corrected=0,diameterError=0;
    int circles=0;
    for(double depth:{210.,255.,320.,390.})for(double tilt:{0.,18.,35.,50.,65.})
    for(double radius:{1.5,3.})for(double az:{0.,1.3,2.9,4.2}){
        double a=tilt*CV_PI/180.;
        V n(sin(a)*cos(az),sin(a)*sin(az),cos(a));
        V u=cv::normalize(n.cross(V(0,1,0))),v=n.cross(u);
        V centre(49.,-14.,depth);
        cv::RotatedRect ellipse[2];
        double area[2];
        for(int eye=0;eye<2;eye++){
            vector<cv::Point2f> edge;
            for(int i=0;i<128;i++){
                double theta=i*CV_PI/64;
                V p=centre+radius*(u*cos(theta)+v*sin(theta));
                edge.emplace_back(float(cam.cx+cam.fx*p[0]/p[2]-eye*(cam.fx/p[2]-cam.offset)/cam.invBase),
                                  float(cam.cy+cam.fx*p[1]/p[2]));
            }
            ellipse[eye]=cv::fitEllipse(edge);
            area[eye]=ellipse[eye].size.area()*.25;
        }
        V q=cam.xyz(ellipse[0].center.x,ellipse[1].center.x,ellipse[0].center.y);
        auto p=circleCenter(q,n,radius);
        uncorrected=max(uncorrected,length(q-centre));corrected=max(corrected,length(p-centre));
        double d=diameter(q,n,area[0],area[1],cam.fx,1./cam.invBase);
        if(d>0)diameterError=max(diameterError,abs(d-2*radius));
        circles++;
    }
    if(uncorrected<.035||corrected>.0002||diameterError>.005)
        throw runtime_error("Perspective centre regression");
    ostringstream o;
    o<<"{\"ok\":true,\"synthetic\":true,\"generated\":"<<trials<<",\"detected\":"<<original.size()
     <<",\"refined\":"<<refined<<",\"median_px\":["<<median(original)<<","<<median(updated)
     <<"],\"p95_px\":["<<original[i]<<","<<updated[i]<<"],\"projected_circles\":"<<circles
     <<",\"projection_worst_mm\":["<<uncorrected<<","<<corrected<<"],\"diameter_worst_mm\":"<<diameterError<<"}";
    return o.str();
}
} // namespace target
