// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "store.hpp"

// Old NPZ recordings have no ellipse boundaries. A fixed-camera turntable
// lets us correct the mean circular-target displacement of the entire pivot.
// This is an explicit 6 mm assumption for pre-correction archives only. The
// in-memory poses and marker map change, never the input file or the scale.
inline void recoverDiscPivot(Capture& scan){
    if(scan.markerModel!=0)throw runtime_error("This scan already uses the newer marker model.");
    if(!scan.hasMarkerJournal||scan.frames.size()<90||scan.world.size()<5)
        throw runtime_error("Use an older turntable NPZ with timed marker observations and a fixed camera.");
    M A=M::zeros();V b{};
    for(auto& frame:scan.frames){
        M B=M::eye()-frame.pose.R;
        A+=B.t()*B;b+=B.t()*frame.pose.t;
    }
    V vals;M axes;
    if(!cv::eigen(A,vals,axes)||vals[1]<scan.frames.size()*.05||abs(vals[2])>1.e-7*vals[1])
        throw runtime_error("A single, well-observed turntable axis is required.");
    V n(axes(2,0),axes(2,1),axes(2,2));
    V c=meanPt(scan.world);
    double hh=0;
    for(V p:scan.world)hh+=pow(n.dot(p-c),2);
    if(sqrt(hh/scan.world.size())>.4||abs(n.dot(c))<40)
        throw runtime_error("The turntable marker plane is uncertain.");
    // The rotation axis fixes two coordinates. Use the marker plane to
    // locate the pivot along that axis.
    A+=(n*n.t())*vals[0];b+=n*(n.dot(c)*vals[0]);
    V pivot;
    if(!cv::solve(A,b,pivot,cv::DECOMP_CHOLESKY)||length(pivot-c)>65||
       !(pivot[2]>195&&pivot[2]<405))
        throw runtime_error("The turntable pivot is outside the expected range.");
    for(auto& frame:scan.frames)if(length(frame.pose(pivot)-pivot)>.005)
        throw runtime_error("The camera or the rotation axis moved during this scan.");
    // Triangulated ellipse centres lie r^2/Z toward the camera, projected
    // into the plate plane. Use a single tangential correction because an
    // old pose has no per-marker ellipse evidence left.
    double depth=.5*(pivot[2]+sqrt(pivot[2]*pivot[2]+36.*(1.-n[2]*n[2])));
    V delta=(V(0.,0.,1.)-n*n[2])*(9./depth);
    for(auto& frame:scan.frames)frame.pose.t+=delta-frame.pose.R*delta;
    for(auto& p:scan.world)p+=delta;
    scan.markerModel=2;scan.pivotShift=length(delta);
}
