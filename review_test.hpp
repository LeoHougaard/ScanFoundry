// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// Exercise the same mouse handlers on the offline viewer. Never capture or
// inject input into the user's active window.
inline void Studio::checkMouse(){
    if(!offlineTest||!hasView())throw runtime_error("Missing offline view");
    bool liveView=inScan();
    auto& v=liveView?dashboard.camera:camera;
    auto old=v;
    int width=viewport.right-viewport.left,height=viewport.bottom-viewport.top;
    int x=viewport.left+width/2,y=viewport.top+height/2;
    auto mouse=[&](UINT msg,int dx=0,int dy=0,WPARAM state=0){
        proc(win,msg,state,MAKELPARAM(x+dx,y+dy));
    };
    if(meshVisible()&&!edgeProfile&&!zbuffer.empty()){
        cv::Point at;
        // Stay clear of the overlaid view and lighting controls.
        auto safe=zbuffer.rowRange(0,max(1,zbuffer.rows-u(112)));
        cv::minMaxLoc(safe,nullptr,nullptr,&at);
        if(safe.at<float>(at)>=1e6)throw runtime_error("No mesh in pick area");
        x=viewport.left+at.x;y=viewport.top+at.y;
        mouse(WM_LBUTTONDOWN);mouse(WM_MOUSEMOVE,1,1);
        if(!picks.empty()||drag)throw runtime_error("Pick before release");
        mouse(WM_LBUTTONUP);
        if(picks.size()!=1)throw runtime_error("Mesh click lost");
        mouse(WM_LBUTTONDOWN);mouse(WM_LBUTTONUP,0,0,MK_SHIFT);
        if(!picks.empty())throw runtime_error("Shift-click undo lost");
        x=viewport.left+width/2;y=viewport.top+height/2;
    }
    v=View3D{};
    mouse(WM_LBUTTONDOWN);mouse(WM_MOUSEMOVE,25);mouse(WM_RBUTTONUP,25);
    if(!drag||dragButton!=WM_LBUTTONDOWN)throw runtime_error("Wrong button ended drag");
    mouse(WM_LBUTTONUP,25);
    double a=20.*CV_PI/180.;
    if(dragButton||!picks.empty()||cv::norm(v.R-rotation(V(0,-1,0),a))>1e-8||
       (liveView&&!dashboard.manual))throw runtime_error("Mouse yaw or drag picked a landmark");
    mouse(WM_LBUTTONDOWN);mouse(WM_LBUTTONUP,0,25);
    mouse(WM_LBUTTONDOWN);mouse(WM_MOUSEMOVE,25);mouse(WM_LBUTTONUP,25);
    if(cv::norm(v.R-rotation(V(1,0,0),a)*rotation(V(0,-1,0),2*a))>1e-8)
        throw runtime_error("Mouse vertical direction or turntable axis");
    v=View3D{};
    mouse(WM_LBUTTONDOWN);mouse(WM_LBUTTONUP,0,200);
    if(cv::norm(v.R-rotation(V(1,0,0),CV_PI*.5))>1e-8)throw runtime_error("Mouse crossed pole");
    v=View3D{};
    mouse(WM_RBUTTONDOWN);mouse(WM_MOUSEMOVE,20,-8);mouse(WM_RBUTTONUP,20,-8);
    mouse(WM_MBUTTONDOWN);mouse(WM_MBUTTONUP,10,18);
    auto center=V(width*.5,height*.5,0);
    if(cv::norm(v.R-M::eye())>1e-9||length(v.anchor(width,height)-center-V(30,10,0))>1e-8)
        throw runtime_error("Right and middle drag must pan pixel for pixel");
    auto world=v.unproject(center,width,height);
    POINT cursor{viewport.left+width/3,viewport.top+height/3};
    ClientToScreen(win,&cursor);wheelZoom(WHEEL_DELTA,cursor);
    if(abs(v.zoom-1./.9)>1e-9||length(v.unproject(center,width,height)-world)>1e-8)
        throw runtime_error("Centered wheel zoom");
    mouse(WM_LBUTTONDOWN);mouse(WM_CANCELMODE);mouse(WM_LBUTTONUP,30);
    if(dragButton||!picks.empty()||cv::norm(v.R-M::eye())>1e-9)
        throw runtime_error("Cancelled gesture affected the viewer");
    v=old;
    if(liveView){
        dashboard.manual=false;wheelZoom(-WHEEL_DELTA,cursor);
        if(dashboard.manual||v.zoom>=old.zoom)throw runtime_error("Wheel interrupted scanner follow");
        v=old;
    }else{scene.release();project();}
}
